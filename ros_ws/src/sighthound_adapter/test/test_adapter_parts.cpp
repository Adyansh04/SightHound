/**
 * @file test_adapter_parts.cpp
 * @brief The adapter's parameters, command watchdog, remote latch, request ids, IMU check and
 *        posture ramp, each on its own.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "sighthound_adapter/adapter_config.hpp"
#include "sighthound_adapter/imu_still_check.hpp"
#include "sighthound_adapter/posture_ramp.hpp"
#include "sighthound_adapter/remote_latch.hpp"
#include "sighthound_adapter/request_book.hpp"
#include "sighthound_adapter/velocity_command.hpp"

namespace sighthound_adapter
{
namespace
{
constexpr std::int64_t kSecond = 1'000'000'000;

TEST(AdapterConfig, DefaultsAreInRange)
{
    EXPECT_NO_THROW(validateRanges(AdapterConfig{}));
}

TEST(AdapterConfig, RefusesAValueOutsideItsRangeNamingIt)
{
    AdapterConfig c;
    c.limits.vx_max_mps = 0.7;
    try
    {
        validateRanges(c);
        FAIL() << "no throw";
    }
    catch (const std::invalid_argument & e)
    {
        EXPECT_NE(std::string(e.what()).find("velocity.vx_max_mps"), std::string::npos);
    }
}

TEST(AdapterConfig, RefusesNan)
{
    AdapterConfig c;
    c.command_timeout_s = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(validateRanges(c), std::invalid_argument);
}

TEST(AdapterConfig, MinimumsAreBoundedByTheirMaximums)
{
    AdapterConfig c;
    c.limits.vx_max_mps = 0.1;
    c.limits.vx_min_mps = 0.2;
    EXPECT_THROW(validateRanges(c), std::invalid_argument);
}

TEST(RemoteCombos, ParsesBothAndDescribesThem)
{
    const RemoteCombos combos = parseRemoteCombos("R1+R2", "R2+A");
    EXPECT_EQ(combos.estop_mask, remoteMask("R1+R2"));
    EXPECT_EQ(combos.resume_mask, remoteMask("R2+A"));
    EXPECT_EQ(combos.description, "R1+R2 stops the robot, R2+A resumes");
}

TEST(RemoteCombos, NamesTheParameterThatIsWrong)
{
    try
    {
        (void)parseRemoteCombos("L1+R2", "R2+A");
        FAIL() << "no throw";
    }
    catch (const std::invalid_argument & e)
    {
        EXPECT_EQ(std::string(e.what()).rfind("remote.estop: ", 0), 0U);
    }
    try
    {
        (void)parseRemoteCombos("R1+R2", "nonsense");
        FAIL() << "no throw";
    }
    catch (const std::invalid_argument & e)
    {
        EXPECT_EQ(std::string(e.what()).rfind("remote.resume: ", 0), 0U);
    }
}

TEST(RemoteCombos, RefusesAResumeThatContainsTheEstop)
{
    EXPECT_THROW((void)parseRemoteCombos("R1+R2", "R1+R2+A"), std::invalid_argument);
}

VelocityLimits walkLimits()
{
    VelocityLimits l;
    l.vx_max_mps = 0.4;
    l.vx_zero_below_mps = 0.02;
    l.vx_min_mps = 0.1;
    l.vyaw_max_rps = 0.6;
    return l;
}

TEST(VelocityCommand, IsStaleBeforeTheFirstCommand)
{
    const VelocityCommand c(walkLimits(), 0.25, 0.5);
    EXPECT_FALSE(c.has());
    EXPECT_FALSE(c.fresh(false, 0, 0));
}

TEST(VelocityCommand, GoesStaleOnEitherClock)
{
    VelocityCommand c(walkLimits(), 0.25, 0.5);
    c.set({0.3, 0.0, 0.0}, 10 * kSecond, 100 * kSecond);
    EXPECT_TRUE(c.fresh(false, 10 * kSecond + 200'000'000, 100 * kSecond + 400'000'000));
    // The ROS clock still, the wall clock running: the wall budget decides.
    EXPECT_FALSE(c.fresh(false, 10 * kSecond, 100 * kSecond + 600'000'000));
    // The wall clock still, the ROS clock running.
    EXPECT_FALSE(c.fresh(false, 10 * kSecond + 300'000'000, 100 * kSecond));
}

TEST(VelocityCommand, StopAndClearMakeItStaleUntilANewOne)
{
    VelocityCommand c(walkLimits(), 0.25, 0.5);
    c.set({0.3, 0.0, 0.0}, 0, 0);
    EXPECT_FALSE(c.fresh(true, 0, 0));
    EXPECT_TRUE(c.fresh(false, 0, 0));
    c.clear();
    EXPECT_FALSE(c.fresh(false, 0, 0));
    c.set({0.3, 0.0, 0.0}, 0, 0);
    EXPECT_TRUE(c.fresh(false, 0, 0));
}

TEST(VelocityCommand, ShapeLimitsAFreshCommandAndZeroesAStaleOne)
{
    VelocityCommand c(walkLimits(), 0.25, 0.5);
    c.set({1.0, 0.0, 0.0}, 0, 0);
    EXPECT_DOUBLE_EQ(c.shape(true).vx_mps, 0.4);
    EXPECT_TRUE(isZero(c.shape(false)));
    EXPECT_TRUE(c.wouldMove());
}

TEST(VelocityCommand, ALiftedStartIsNotRaisedAgainWhileWalking)
{
    VelocityCommand c(walkLimits(), 0.25, 0.5);
    c.set({0.05, 0.0, 0.0}, 0, 0);
    // From a stop (armed): raised to the gait's floor.
    EXPECT_DOUBLE_EQ(c.shape(true).vx_mps, 0.1);
    c.set({0.2, 0.0, 0.0}, 0, 0);
    EXPECT_DOUBLE_EQ(c.shape(true).vx_mps, 0.2);
    // Walking, then a slow-down into the deadband: stopped instead of raised.
    c.set({0.05, 0.0, 0.0}, 0, 0);
    EXPECT_DOUBLE_EQ(c.shape(true).vx_mps, 0.0);
    // A stale step rearms the lift.
    (void)c.shape(false);
    EXPECT_DOUBLE_EQ(c.shape(true).vx_mps, 0.1);
}

TEST(RemoteLatch, StopsWhenTheComboCompletesInAnyOrder)
{
    RemoteLatch latch(remoteMask("R1+R2"), remoteMask("R2+A"));
    const std::uint16_t r1 = remoteMask("R1");
    const std::uint16_t r2 = remoteMask("R2");
    EXPECT_EQ(latch.onKeys(r2, false).action, RemoteAction::kNone);
    EXPECT_EQ(latch.onKeys(r2 | r1, false).action, RemoteAction::kStop);
    EXPECT_EQ(latch.onKeys(r2 | r1, false).action, RemoteAction::kNone);
}

TEST(RemoteLatch, ReportsTheFirstWordOnce)
{
    RemoteLatch latch(remoteMask("R1+R2"), remoteMask("R2+A"));
    EXPECT_TRUE(latch.onKeys(0, false).first);
    EXPECT_FALSE(latch.onKeys(0, false).first);
}

TEST(RemoteLatch, ResumesOnlyWhileStoppedAndNotWhileTheEstopIsHeld)
{
    RemoteLatch latch(remoteMask("R1+R2"), remoteMask("R2+A"));
    const std::uint16_t r1 = remoteMask("R1");
    const std::uint16_t r2a = remoteMask("R2+A");
    // Not stopped: the resume combination does nothing.
    EXPECT_EQ(latch.onKeys(r2a, false).action, RemoteAction::kNone);
    EXPECT_EQ(latch.onKeys(0, true).action, RemoteAction::kNone);
    // Stopped, e-stop held with the resume buttons: stop wins, no resume.
    EXPECT_EQ(latch.onKeys(r2a | r1, true).action, RemoteAction::kStop);
    EXPECT_EQ(latch.onKeys(0, true).action, RemoteAction::kNone);
    EXPECT_EQ(latch.onKeys(r2a, true).action, RemoteAction::kResume);
}

TEST(RemoteLatch, AComboHeldFromTheStartDoesNothingUntilReleasedAndPressedAgain)
{
    RemoteLatch latch(remoteMask("R1+R2"), remoteMask("R2+A"));
    const std::uint16_t both = remoteMask("R1+R2");
    EXPECT_EQ(latch.onKeys(both, false).action, RemoteAction::kStop);
    EXPECT_EQ(latch.onKeys(both, false).action, RemoteAction::kNone);
    EXPECT_EQ(latch.onKeys(0, false).action, RemoteAction::kNone);
    EXPECT_EQ(latch.onKeys(both, false).action, RemoteAction::kStop);
}

TEST(RequestBook, NumbersFromOneAndAnswersOnce)
{
    RequestBook book;
    const std::int64_t a = book.issue(SportApi::kMove, false);
    const std::int64_t b = book.issue(SportApi::kStopMove, false);
    EXPECT_EQ(a, 1);
    EXPECT_EQ(b, 2);
    EXPECT_EQ(book.take(b), static_cast<std::int64_t>(SportApi::kStopMove));
    EXPECT_FALSE(book.take(b).has_value());
    EXPECT_EQ(book.take(a), static_cast<std::int64_t>(SportApi::kMove));
    EXPECT_EQ(book.pending(), 0U);
}

TEST(RequestBook, DoesNotRememberRequestsWithoutAnAnswer)
{
    RequestBook book;
    const std::int64_t id = book.issue(SportApi::kMove, true);
    EXPECT_EQ(book.pending(), 0U);
    EXPECT_FALSE(book.take(id).has_value());
}

TEST(RequestBook, DropsTheOldestBeyondItsBound)
{
    RequestBook book;
    for (std::size_t i = 0; i <= RequestBook::kMaxPending; ++i)
    {
        (void)book.issue(SportApi::kBalanceStand, false);
    }
    EXPECT_EQ(book.pending(), RequestBook::kMaxPending);
    EXPECT_FALSE(book.take(1).has_value());
    EXPECT_TRUE(book.take(2).has_value());
}

TEST(ImuStillCheck, PassesAnUprightStillImuAfterTheSamples)
{
    ImuStillCheck check(ImuStillConfig{3, 0.05, 0.17, 1.0});
    const std::array<float, 4> level{1.0F, 0.0F, 0.0F, 0.0F};
    const std::array<float, 3> still{0.0F, 0.0F, 0.0F};
    const std::array<float, 3> up{0.0F, 0.0F, 9.81F};
    EXPECT_FALSE(check.add(level, still, up).has_value());
    EXPECT_FALSE(check.add(level, still, up).has_value());
    const auto verdict = check.add(level, still, up);
    ASSERT_TRUE(verdict.has_value());
    EXPECT_TRUE(verdict->passed);
    EXPECT_NEAR(verdict->check.accel_norm_mps2, 9.81, 1e-4);
    // It decides once.
    EXPECT_FALSE(check.add(level, still, up).has_value());
}

TEST(ImuStillCheck, DoesNotCountSamplesWhileTurning)
{
    ImuStillCheck check(ImuStillConfig{1, 0.05, 0.17, 1.0});
    const std::array<float, 4> level{1.0F, 0.0F, 0.0F, 0.0F};
    const std::array<float, 3> up{0.0F, 0.0F, 9.81F};
    EXPECT_FALSE(check.add(level, {0.0F, 0.0F, 0.5F}, up).has_value());
    EXPECT_TRUE(check.add(level, {0.0F, 0.0F, 0.0F}, up).has_value());
}

TEST(ImuStillCheck, FailsWhenTheAccelerometerIsInG)
{
    ImuStillCheck check(ImuStillConfig{1, 0.05, 0.17, 1.0});
    const auto verdict = check.add({1.0F, 0.0F, 0.0F, 0.0F}, {0, 0, 0}, {0.0F, 0.0F, 1.0F});
    ASSERT_TRUE(verdict.has_value());
    EXPECT_FALSE(verdict->passed);
}

TEST(ImuStillCheck, FailsWhenTheAxesDisagree)
{
    ImuStillCheck check(ImuStillConfig{1, 0.05, 0.17, 1.0});
    const auto verdict = check.add({1.0F, 0.0F, 0.0F, 0.0F}, {0, 0, 0}, {9.81F, 0.0F, 0.0F});
    ASSERT_TRUE(verdict.has_value());
    EXPECT_FALSE(verdict->passed);
}

using Sent = std::vector<std::pair<SportApi, std::string>>;

SendRequest recorder(Sent & sent, bool ok = true)
{
    return [&sent, ok](SportApi api, const std::string & parameter) {
        if (ok)
        {
            sent.emplace_back(api, parameter);
        }
        return ok;
    };
}

constexpr std::uint8_t kBalanceStandMode = 1;
constexpr std::uint8_t kJointLockMode = 6;
constexpr std::uint8_t kPoseMode = 2;

PostureRamp aiRamp()
{
    PostureRamp ramp(PostureLimits{}, 0.05);
    ramp.selectApi(postureApiFor("ai"));
    return ramp;
}

TEST(PostureRamp, TargetsAreClampedAndTheHeightDroppedWithoutBodyHeight)
{
    PostureRamp ramp = aiRamp();
    ramp.setTarget({1.0, 0.0, 0.0, 0.5});
    EXPECT_DOUBLE_EQ(ramp.target().roll_rad, PostureLimits{}.roll_max_rad);
    EXPECT_DOUBLE_EQ(ramp.target().height_offset_m, PostureLimits{}.height_max_m);
    EXPECT_TRUE(ramp.markHeightUnsupported());
    EXPECT_FALSE(ramp.markHeightUnsupported());
    ramp.setTarget({0.1, 0.0, 0.0, 0.04});
    EXPECT_DOUBLE_EQ(ramp.target().height_offset_m, 0.0);
}

TEST(PostureRamp, SendsEulerThenHeightAndAdvancesByTheRate)
{
    PostureRamp ramp = aiRamp();
    ramp.setTarget({0.2, 0.0, 0.0, -0.05});
    Sent sent;
    EXPECT_TRUE(ramp.active());
    EXPECT_EQ(ramp.step(kBalanceStandMode, recorder(sent)), RampStep::kAdvanced);
    ASSERT_EQ(sent.size(), 2U);
    EXPECT_EQ(sent[0].first, SportApi::kAiEuler);
    EXPECT_EQ(sent[1].first, SportApi::kBodyHeight);
    EXPECT_NEAR(ramp.commanded().roll_rad, 0.4 * 0.05, 1e-12);
    EXPECT_TRUE(ramp.held());
}

TEST(PostureRamp, DoesNotAdvancePastARefusedRequest)
{
    PostureRamp ramp = aiRamp();
    ramp.setTarget({0.2, 0.0, 0.0, 0.0});
    Sent sent;
    EXPECT_EQ(ramp.step(kBalanceStandMode, recorder(sent, false)), RampStep::kNotSent);
    EXPECT_FALSE(ramp.held());
}

TEST(PostureRamp, WaitsForTheBalanceStandInJointLock)
{
    PostureRamp ramp = aiRamp();
    ramp.setTarget({0.2, 0.0, 0.0, 0.0});
    Sent sent;
    EXPECT_EQ(ramp.step(kJointLockMode, recorder(sent)), RampStep::kNeedsBalanceStand);
    EXPECT_TRUE(sent.empty());
    EXPECT_EQ(ramp.step(5, recorder(sent)), RampStep::kIdle);
}

TEST(PostureRamp, NormalControllerEntersPoseModeBeforeTheFirstTiltAndLeavesWhenLevel)
{
    PostureRamp ramp(PostureLimits{}, 0.05);
    ramp.selectApi(postureApiFor("normal"));
    ramp.setTarget({0.02, 0.0, 0.0, 0.0});
    Sent sent;
    EXPECT_EQ(ramp.step(kBalanceStandMode, recorder(sent)), RampStep::kAdvanced);
    ASSERT_EQ(sent.size(), 3U);
    EXPECT_EQ(sent[0].first, SportApi::kPose);
    EXPECT_EQ(sent[1].first, SportApi::kSwitchEulerMode);
    EXPECT_EQ(sent[2].first, SportApi::kNormalEuler);
    // At the target: nothing new is sent, pose mode stays.
    sent.clear();
    EXPECT_EQ(ramp.step(kPoseMode, recorder(sent)), RampStep::kAdvanced);
    EXPECT_TRUE(sent.empty());
    // Back to level: Euler, then the pose mode is left in reverse order.
    ramp.returnToNeutral();
    EXPECT_EQ(ramp.step(kPoseMode, recorder(sent)), RampStep::kAdvanced);
    ASSERT_EQ(sent.size(), 3U);
    EXPECT_EQ(sent[0].first, SportApi::kNormalEuler);
    EXPECT_EQ(sent[1].first, SportApi::kSwitchEulerMode);
    EXPECT_EQ(sent[1].second, flagParameter(false));
    EXPECT_EQ(sent[2].first, SportApi::kPose);
    EXPECT_EQ(sent[2].second, flagParameter(false));
    EXPECT_FALSE(ramp.held());
}

TEST(PostureRamp, PoseModeIsNotEnteredWhenItsFirstCallIsRefused)
{
    PostureRamp ramp(PostureLimits{}, 0.05);
    ramp.selectApi(postureApiFor("normal"));
    ramp.setTarget({0.02, 0.0, 0.0, 0.0});
    Sent sent;
    EXPECT_EQ(ramp.step(kBalanceStandMode, recorder(sent, false)), RampStep::kNotSent);
    EXPECT_FALSE(ramp.held());
}

TEST(PostureRamp, UnsupportedEulerClearsThePostureAndSelectingAControllerForgetsIt)
{
    PostureRamp ramp = aiRamp();
    ramp.setTarget({0.1, 0.0, 0.0, 0.0});
    Sent sent;
    (void)ramp.step(kBalanceStandMode, recorder(sent));
    EXPECT_TRUE(ramp.markEulerUnsupported());
    EXPECT_FALSE(ramp.markEulerUnsupported());
    EXPECT_TRUE(ramp.eulerUnsupported());
    EXPECT_FALSE(ramp.active());
    ramp.selectApi(postureApiFor("normal"));
    EXPECT_FALSE(ramp.eulerUnsupported());
    EXPECT_EQ(ramp.api().euler, SportApi::kNormalEuler);
}

SettleMonitor monitor()
{
    return SettleMonitor(SettleConfig{0.05, 0.3, 5.0});
}

TEST(SettleMonitor, SettlesAfterTheHoldTimeWithinTolerance)
{
    SettleMonitor m = monitor();
    m.start(0);
    const Attitude target{0.1, 0.0, 0.0, 0.0};
    const Attitude stance{0.01, 0.0, 0.0, 0.0};
    const Attitude measured{0.11, 0.0, 0.0, 0.0};
    const auto first = m.evaluate(kSecond, target, target, measured, stance);
    EXPECT_EQ(first.outcome, SettleOutcome::kRunning);
    EXPECT_NEAR(first.error_rad, 0.0, 1e-12);
    EXPECT_NEAR(first.relative.roll_rad, 0.1, 1e-12);
    EXPECT_EQ(
        m.evaluate(kSecond + 299'000'000, target, target, measured, stance).outcome,
        SettleOutcome::kRunning);
    EXPECT_EQ(
        m.evaluate(kSecond + 300'000'000, target, target, measured, stance).outcome,
        SettleOutcome::kSettled);
}

TEST(SettleMonitor, LeavingTheToleranceRestartsTheHold)
{
    SettleMonitor m = monitor();
    m.start(0);
    const Attitude target{0.1, 0.0, 0.0, 0.0};
    const Attitude zero{};
    (void)m.evaluate(kSecond, target, target, target, zero);
    (void)m.evaluate(kSecond + 200'000'000, target, target, zero, zero);
    EXPECT_EQ(
        m.evaluate(kSecond + 400'000'000, target, target, target, zero).outcome,
        SettleOutcome::kRunning);
}

TEST(SettleMonitor, NotSettledWhileTheRampStillMoves)
{
    SettleMonitor m = monitor();
    m.start(0);
    const Attitude target{0.1, 0.0, 0.0, 0.0};
    EXPECT_EQ(
        m.evaluate(kSecond, Attitude{}, target, target, Attitude{}).outcome,
        SettleOutcome::kRunning);
    EXPECT_EQ(
        m.evaluate(2 * kSecond, Attitude{}, target, target, Attitude{}).outcome,
        SettleOutcome::kRunning);
}

TEST(SettleMonitor, TimesOutOnlyOutsideTheTolerance)
{
    SettleMonitor m = monitor();
    m.start(kSecond);
    const Attitude target{0.1, 0.0, 0.0, 0.0};
    const auto late = m.evaluate(6 * kSecond + 1, target, target, Attitude{}, Attitude{});
    EXPECT_EQ(late.outcome, SettleOutcome::kTimedOut);
    EXPECT_NEAR(late.error_rad, 0.1, 1e-12);
    EXPECT_EQ(
        m.evaluate(6 * kSecond, target, target, Attitude{}, Attitude{}).outcome,
        SettleOutcome::kRunning);
    // Within tolerance past the timeout is the hold's business, not a timeout.
    EXPECT_NE(
        m.evaluate(7 * kSecond, target, target, target, Attitude{}).outcome,
        SettleOutcome::kTimedOut);
}

}  // namespace
}  // namespace sighthound_adapter
