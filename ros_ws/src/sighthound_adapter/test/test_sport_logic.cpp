/**
 * @file test_sport_logic.cpp
 * @brief The adapter's limits, deadband, posture ramp and request parameters.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

#include "sighthound_adapter/sport_logic.hpp"

namespace sighthound_adapter
{
namespace
{
VelocityLimits simLimits()
{
    VelocityLimits l;
    l.vx_max_mps = 0.4;
    l.vy_max_mps = 0.0;
    l.vyaw_max_rps = 0.6;
    l.vx_zero_below_mps = 0.02;
    l.vyaw_zero_below_rps = 0.05;
    l.vx_min_mps = 0.1;
    l.vyaw_min_rps = 0.15;
    l.vyaw_start_rps = 0.02;
    return l;
}

TEST(LimitVelocity, ClampsKeepsSignsAndDropsLateralWhenTheGaitCannotStrafe)
{
    const Velocity v = limitVelocity({1.0, 0.3, -2.0}, simLimits());
    EXPECT_DOUBLE_EQ(v.vx_mps, 0.4);
    EXPECT_DOUBLE_EQ(v.vy_mps, 0.0);
    EXPECT_DOUBLE_EQ(v.vyaw_rps, -0.6);
}

TEST(LimitVelocity, ZeroesNoiseAndLiftsSmallCommandsOutOfTheDeadband)
{
    const Velocity noise = limitVelocity({0.01, 0.0, -0.04}, simLimits());
    EXPECT_TRUE(isZero(noise));
    const Velocity small = limitVelocity({-0.05, 0.0, 0.08}, simLimits());
    EXPECT_DOUBLE_EQ(small.vx_mps, -0.1);
    EXPECT_DOUBLE_EQ(small.vyaw_rps, 0.08);  // walking: steering passes unchanged
    const Velocity turn = limitVelocity({0.0, 0.0, 0.08}, simLimits());
    EXPECT_DOUBLE_EQ(turn.vyaw_rps, 0.15);  // in place: lifted out of the deadband
    EXPECT_TRUE(isZero(limitVelocity({0.0, 0.0, -0.04}, simLimits())));
}

TEST(LimitVelocity, WalkingKeepsFineSteeringAndClampsTheRest)
{
    EXPECT_DOUBLE_EQ(limitVelocity({0.35, 0.0, 0.03}, simLimits()).vyaw_rps, 0.03);
    EXPECT_DOUBLE_EQ(limitVelocity({0.35, 0.0, -0.01}, simLimits()).vyaw_rps, -0.01);
    EXPECT_DOUBLE_EQ(limitVelocity({0.35, 0.0, 2.0}, simLimits()).vyaw_rps, 0.6);
}

TEST(LimitVelocity, NonFiniteCommandsStopThatAxis)
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const Velocity v =
        limitVelocity({nan, 0.0, std::numeric_limits<double>::infinity()}, simLimits());
    EXPECT_TRUE(isZero(v));
}

TEST(LimitVelocity, CapsThePlanarSpeedAndCountsAStrafeAsWalking)
{
    VelocityLimits limits = simLimits();
    limits.vy_max_mps = 0.4;
    const Velocity diagonal = limitVelocity({0.4, 0.4, 0.0}, limits);
    EXPECT_NEAR(std::hypot(diagonal.vx_mps, diagonal.vy_mps), 0.4, 1e-12);
    EXPECT_NEAR(diagonal.vx_mps, diagonal.vy_mps, 1e-12);
    // Strafing, fine steering passes as it does walking forward.
    EXPECT_DOUBLE_EQ(limitVelocity({0.0, 0.3, 0.08}, limits).vyaw_rps, 0.08);
}

TEST(LimitVelocity, OnlyAStartFromAStopIsLiftedOutOfTheDeadband)
{
    const VelocityLimits limits = simLimits();
    bool armed = true;
    // Starting: a small command is raised so the gait moves at all.
    armed = vxLiftArmed(armed, 0.05, limits);
    EXPECT_DOUBLE_EQ(limitVelocity({0.05, 0.0, 0.0}, limits, armed).vx_mps, 0.1);
    // Walking, then slowed below the gait's floor: stop, also while the slow command persists.
    armed = vxLiftArmed(armed, 0.3, limits);
    for (const double slowed : {0.08, 0.05, 0.05})
    {
        armed = vxLiftArmed(armed, slowed, limits);
        EXPECT_DOUBLE_EQ(limitVelocity({slowed, 0.0, 0.0}, limits, armed).vx_mps, 0.0);
    }
    // A stop command re-arms it.
    armed = vxLiftArmed(armed, 0.0, limits);
    armed = vxLiftArmed(armed, -0.05, limits);
    EXPECT_DOUBLE_EQ(limitVelocity({-0.05, 0.0, 0.0}, limits, armed).vx_mps, -0.1);
    // Not lifted, noise below zero_below stays zero and full commands pass.
    EXPECT_DOUBLE_EQ(limitVelocity({0.01, 0.0, 0.0}, limits, false).vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(limitVelocity({0.25, 0.0, 0.0}, limits, false).vx_mps, 0.25);
}

TEST(LimitVelocity, OnlyATurnFromAStopStartsBelowTheZeroThreshold)
{
    const VelocityLimits limits = simLimits();
    bool armed = true;
    // Standing, a controller's first ramp step (0.03 rad/s) starts the turn at its floor.
    armed = vyawLiftArmed(armed, 0.03, limits);
    EXPECT_DOUBLE_EQ(limitVelocity({0.0, 0.0, 0.03}, limits, true, armed).vyaw_rps, 0.15);
    // The ramp grows past the floor: the turn runs at what it asks.
    armed = vyawLiftArmed(armed, 0.3, limits);
    EXPECT_DOUBLE_EQ(limitVelocity({0.0, 0.0, 0.3}, limits, true, armed).vyaw_rps, 0.3);
    // Its end slows through the same small rates: below 0.05 rad/s it stops, and stays stopped.
    for (const double ending : {0.1, 0.04, 0.03, 0.03})
    {
        armed = vyawLiftArmed(armed, ending, limits);
        EXPECT_DOUBLE_EQ(
            limitVelocity({0.0, 0.0, ending}, limits, true, armed).vyaw_rps,
            ending >= 0.05 ? 0.15 : 0.0);
    }
    // No turn asked re-arms it; a turn the other way then starts too.
    armed = vyawLiftArmed(armed, 0.0, limits);
    armed = vyawLiftArmed(armed, -0.03, limits);
    EXPECT_DOUBLE_EQ(limitVelocity({0.0, 0.0, -0.03}, limits, true, armed).vyaw_rps, -0.15);
    // Noise below the start stays zero, and walking yaw passes unchanged.
    EXPECT_DOUBLE_EQ(limitVelocity({0.0, 0.0, 0.01}, limits, true, true).vyaw_rps, 0.0);
    EXPECT_DOUBLE_EQ(limitVelocity({0.2, 0.0, 0.03}, limits, true, true).vyaw_rps, 0.03);
    // Off when vyaw_start_rps is 0: the zero threshold alone decides.
    VelocityLimits off = limits;
    off.vyaw_start_rps = 0.0;
    EXPECT_DOUBLE_EQ(limitVelocity({0.0, 0.0, 0.03}, off, true, true).vyaw_rps, 0.0);
}

TEST(Posture, ClampsToTheLimitsAndRampsAtTheRate)
{
    const PostureLimits limits;  // pitch 0.3 rad, 0.4 rad/s, height -0.10..0.05 m at 0.1 m/s
    const Attitude target = clampAttitude({0.0, 0.5, 0.0, -0.3}, limits);
    EXPECT_DOUBLE_EQ(target.pitch_rad, 0.3);
    EXPECT_DOUBLE_EQ(target.height_offset_m, -0.10);

    Attitude a;
    int steps = 0;
    while (!sameAttitude(a, target) && steps < 100)
    {
        a = stepToward(a, target, limits, 0.05);
        ++steps;
    }
    // 0.3 rad at 0.4 rad/s is 0.75 s; 0.1 m at 0.1 m/s is 1 s: 20 steps of 50 ms.
    EXPECT_EQ(steps, 20);
    EXPECT_NEAR(stepToward(Attitude{}, target, limits, 0.05).pitch_rad, 0.02, 1e-12);
}

TEST(Posture, ErrorIsTheLargerOfRollAndPitch)
{
    EXPECT_NEAR(attitudeError({0.01, -0.3, 0.2, 0.0}, {0.0, -0.25, 0.0, -0.05}), 0.05, 1e-12);
}

TEST(Parameters, AreTheJsonTheSportServiceReads)
{
    EXPECT_EQ(moveParameter({0.3, 0.0, -0.25}), R"({"x":0.3000,"y":0.0000,"z":-0.2500})");
    EXPECT_EQ(eulerParameter({0.0, -0.3, 0.0, 0.0}), R"({"x":0.0000,"y":-0.3000,"z":0.0000})");
    EXPECT_EQ(bodyHeightParameter(-0.05), R"({"data":-0.0500})");
    EXPECT_EQ(flagParameter(true), R"({"data":true})");
    EXPECT_EQ(flagParameter(false), R"({"data":false})");
}

TEST(Posture, CallsFollowTheController)
{
    // The normal controller: Unitree's 2024 B2 client, Euler in pose mode.
    constexpr PostureApi normal = postureApiFor("normal");
    EXPECT_EQ(normal.euler, SportApi::kNormalEuler);
    EXPECT_EQ(static_cast<int>(normal.euler), 1007);
    EXPECT_TRUE(normal.pose_mode);
    // The ai controller and the simulator: unitree_sdk2's current B2 client.
    for (const auto * mode : {"ai", ""})
    {
        EXPECT_EQ(static_cast<int>(postureApiFor(mode).euler), 1051) << mode;
        EXPECT_FALSE(postureApiFor(mode).pose_mode) << mode;
    }
    EXPECT_EQ(static_cast<int>(SportApi::kPose), 1028);
    EXPECT_EQ(static_cast<int>(SportApi::kSwitchEulerMode), 1037);
}

TEST(Modes, OnlyStandingAndLocomotionTakeMove)
{
    EXPECT_TRUE(modeAcceptsMove(1));
    EXPECT_TRUE(modeAcceptsMove(2));  // the B2's pose mode after a posture
    EXPECT_TRUE(modeAcceptsMove(3));
    EXPECT_FALSE(modeAcceptsMove(6));   // joint lock after StandUp
    EXPECT_FALSE(modeAcceptsMove(5));   // lying
    EXPECT_FALSE(modeAcceptsMove(20));  // Euler
}

TEST(Modes, PostureNeedsBalanceStandOrAPoseMode)
{
    EXPECT_TRUE(modeAcceptsPosture(1));
    EXPECT_TRUE(modeAcceptsPosture(2));   // the normal controller's pose mode
    EXPECT_TRUE(modeAcceptsPosture(20));  // the ai controller's Euler pose
    EXPECT_FALSE(modeAcceptsPosture(6));  // joint lock: BalanceStand first
    EXPECT_FALSE(modeAcceptsPosture(3));  // walking
    EXPECT_FALSE(modeAcceptsPosture(7));  // damping
}

TEST(Modes, OnlyAStandingRobotIsSwitchedToBalanceStand)
{
    EXPECT_TRUE(modeAllowsBalanceStand(6));   // joint lock after StandUp
    EXPECT_FALSE(modeAllowsBalanceStand(5));  // lying
    EXPECT_FALSE(modeAllowsBalanceStand(7));  // damping
    EXPECT_FALSE(modeAllowsBalanceStand(8));  // recovery stand
    EXPECT_FALSE(modeAllowsBalanceStand(0));  // idle
}

TEST(Modes, TheControllerIsSwitchedOnlyOnTheGround)
{
    EXPECT_TRUE(modeAllowsControllerSwitch(5));   // lying
    EXPECT_TRUE(modeAllowsControllerSwitch(7));   // damping
    EXPECT_FALSE(modeAllowsControllerSwitch(1));  // balance stand
    EXPECT_FALSE(modeAllowsControllerSwitch(2));  // pose
    EXPECT_FALSE(modeAllowsControllerSwitch(6));  // joint lock
    EXPECT_FALSE(modeAllowsControllerSwitch(0));  // idle
}

TEST(Imu, AStillRobotsAccelerometerPointsAlongItsUpAxis)
{
    // Level: +9.81 on z.
    auto level = checkImu({1.0F, 0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 9.81F});
    EXPECT_NEAR(level.axis_error_rad, 0.0, 1e-3);  // 0.06 deg
    EXPECT_NEAR(level.accel_norm_mps2, 9.81, 1e-3);
    // Nose down 0.3 rad about y: gravity tilts toward +x in the body frame.
    const float h = 0.15F;
    auto pitched = checkImu(
        {std::cos(h), 0.0F, std::sin(h), 0.0F},
        {-9.81F * std::sin(0.3F), 0.0F, 9.81F * std::cos(0.3F)});
    EXPECT_NEAR(pitched.axis_error_rad, 0.0, 1e-3);
    // The same reading with the quaternion taken as (x, y, z, w): the axes disagree.
    auto swapped = checkImu(
        {0.0F, std::sin(h), 0.0F, std::cos(h)},
        {-9.81F * std::sin(0.3F), 0.0F, 9.81F * std::cos(0.3F)});
    EXPECT_GT(swapped.axis_error_rad, 0.5);
    // An accelerometer in g.
    EXPECT_NEAR(checkImu({1.0F, 0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F}).accel_norm_mps2, 1.0, 1e-6);
}

TEST(Joints, FollowUnitreesMotorOrder)
{
    EXPECT_EQ(kJointNames[0], "FR_hip_joint");
    EXPECT_EQ(kJointNames[3], "FL_hip_joint");
    EXPECT_EQ(kJointNames[6], "RR_hip_joint");
    EXPECT_EQ(kJointNames[11], "RL_calf_joint");
}

TEST(MotionMode, ReadsTheNameFromCheckModesReply)
{
    // The B2's reply on 28 Nov 2026, the organisers' FSM having selected the learned gait.
    EXPECT_EQ(motionModeName(R"({"form":"0","name":"ai"})"), "ai");
    EXPECT_EQ(motionModeName(R"({"name": "normal", "form": "0"})"), "normal");
    // No controller selected.
    EXPECT_EQ(motionModeName(R"({"form":"0","name":""})"), "");
    EXPECT_EQ(motionModeName(R"({"form":"0"})"), std::nullopt);
    EXPECT_EQ(motionModeName(""), std::nullopt);
    EXPECT_EQ(motionModeName(R"({"name":)"), std::nullopt);
    EXPECT_EQ(motionModeName(R"({"name":"ai)"), std::nullopt);
}

TEST(Remote, MasksFollowUnitreesKeyBits)
{
    EXPECT_EQ(remoteMask("R1+R2"), 0x0011);
    EXPECT_EQ(remoteMask("R2+A"), 0x0110);
    EXPECT_EQ(remoteMask("R2+B"), 0x0210);
    EXPECT_EQ(remoteMask("R2+Y"), 0x0810);
    // Unitree's B2 remote page: select enters pose mode, X visual walking.
    EXPECT_THROW(static_cast<void>(remoteMask("select")), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(remoteMask("R1+X")), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(remoteMask("")), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(remoteMask("R1+Z")), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(remoteMask("R1++R2")), std::invalid_argument);
    // L2+B damps the B2 and START changes its gait: never the adapter's.
    EXPECT_THROW(static_cast<void>(remoteMask("L2+B")), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(remoteMask("R1+start")), std::invalid_argument);
}

TEST(Remote, ComboFiresOnceWhenItCompletesInAnyOrder)
{
    const std::uint16_t estop = remoteMask("R1+R2");
    EXPECT_TRUE(comboWentDown(0x0000, 0x0011, estop));   // both at once
    EXPECT_TRUE(comboWentDown(0x0010, 0x0011, estop));   // R2 first, then R1
    EXPECT_TRUE(comboWentDown(0x0001, 0x0111, estop));   // with A held too
    EXPECT_FALSE(comboWentDown(0x0000, 0x0001, estop));  // R1 alone
    EXPECT_FALSE(comboWentDown(0x0011, 0x0011, estop));  // still held: no second stop
    EXPECT_FALSE(comboWentDown(0x0011, 0x0010, estop));  // released
}

TEST(Remote, KeysComeFromLowStatesRemotePacket)
{
    // A packet the B2 sent in its normal controller, R1 and R2 held.
    std::array<std::uint8_t, 40> packet{0x55, 0x51, 0x11, 0x00, 90, 136, 159, 58};
    EXPECT_EQ(remoteKeys(packet), 0x0011);
    packet[3] = 0x01;  // A, bit 8
    EXPECT_EQ(remoteKeys(packet), 0x0111);
    // The simulator's LowState leaves the packet zero: no remote there.
    EXPECT_EQ(remoteKeys(std::array<std::uint8_t, 40>{}), std::nullopt);
    EXPECT_EQ(remoteKeys(std::array<std::uint8_t, 3>{0x55, 0x51, 0x11}), std::nullopt);
}

TEST(RequestGate, StopMoveAlwaysGoesOut)
{
    EXPECT_TRUE(
        requestAllowed(SportApi::kStopMove, {.stopping = true, .mode_ok = false, .stopped = true}));
}

TEST(RequestGate, NothingElseGoesOutWhileShuttingDownOrOnTheWrongController)
{
    EXPECT_FALSE(requestAllowed(SportApi::kMove, {.stopping = true}));
    EXPECT_FALSE(requestAllowed(SportApi::kStandUp, {.mode_ok = false}));
    EXPECT_FALSE(requestAllowed(SportApi::kNormalEuler, {.mode_ok = false}));
    EXPECT_TRUE(requestAllowed(SportApi::kMove, {}));
}

TEST(RequestGate, TheLatchedStopRefusesMotionAndStandingButNotTheReturnToNeutral)
{
    const RequestGate stopped{.stopped = true};
    EXPECT_FALSE(requestAllowed(SportApi::kMove, stopped));
    EXPECT_FALSE(requestAllowed(SportApi::kStandUp, stopped));
    EXPECT_FALSE(requestAllowed(SportApi::kStandDown, stopped));
    EXPECT_FALSE(requestAllowed(SportApi::kBalanceStand, stopped));
    EXPECT_TRUE(requestAllowed(SportApi::kAiEuler, stopped));
    EXPECT_TRUE(requestAllowed(SportApi::kBodyHeight, stopped));
    EXPECT_TRUE(requestAllowed(SportApi::kPose, stopped));
    EXPECT_TRUE(requestAllowed(SportApi::kSwitchEulerMode, stopped));
}

TEST(Staleness, AnOldOrNanAgeIsStale)
{
    EXPECT_FALSE(isStale(0.1, 0.5));
    EXPECT_FALSE(isStale(0.5, 0.5));
    EXPECT_TRUE(isStale(0.51, 0.5));
    EXPECT_TRUE(isStale(std::numeric_limits<double>::quiet_NaN(), 0.5));
}

TEST(Staleness, TheRosClockIsStalledOnlyWhenActiveAndAtZero)
{
    EXPECT_TRUE(rosClockStalled(true, 0));
    EXPECT_FALSE(rosClockStalled(true, 1));
    EXPECT_FALSE(rosClockStalled(false, 0));
}

TEST(StopMove, ARefusalIsSentAgainAFewTimes)
{
    EXPECT_FALSE(stopNeedsRetry(0, 0));
    EXPECT_TRUE(stopNeedsRetry(-1, 0));
    EXPECT_TRUE(stopNeedsRetry(-1, kMaxStopRetries - 1));
    EXPECT_FALSE(stopNeedsRetry(-1, kMaxStopRetries));
    EXPECT_FALSE(stopNeedsRetry(kApiNotImplemented, 0));
}

TEST(RangeError, NamesTheParameterOutsideItsRangeOrNan)
{
    EXPECT_EQ(rangeError("a", 0.5, 0.0, 1.0), std::nullopt);
    EXPECT_EQ(rangeError("a", 1.0, 0.0, 1.0), std::nullopt);
    const auto high = rangeError("posture.still_speed_mps", 3.0, 0.0, 0.2);
    ASSERT_TRUE(high.has_value());
    EXPECT_NE(high->find("posture.still_speed_mps"), std::string::npos);
    EXPECT_TRUE(rangeError("a", -0.1, 0.0, 1.0).has_value());
    EXPECT_TRUE(rangeError("a", std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0).has_value());
}

TEST(Velocity, AZeroForwardMaximumStopsAllPlanarMotion)
{
    VelocityLimits l = simLimits();
    l.vy_max_mps = 0.4;
    l.vx_max_mps = 0.0;
    const Velocity v = limitVelocity({0.3, 0.3, 0.0}, l);
    EXPECT_EQ(v.vx_mps, 0.0);
    EXPECT_EQ(v.vy_mps, 0.0);
}

}  // namespace
}  // namespace sighthound_adapter
