/**
 * @file test_nervros_executor.cpp
 * @brief The executor node against the real catalog and macros: what it serves, what it refuses,
 *        a dry run, and a stop.
 *
 * One process on a private domain. A dry run and a validation need no skill servers, so none are
 * started; the action servers the stop follows simply never come up.
 */

#include <gmock/gmock.h>

#include <behaviortree_cpp/contrib/json.hpp>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <future>
#include <memory>
#include <mutex>
#include <nervros_interfaces/action/execute_mission.hpp>
#include <nervros_interfaces/msg/robot_state.hpp>
#include <nervros_interfaces/srv/get_catalog.hpp>
#include <nervros_interfaces/srv/stop_all.hpp>
#include <nervros_interfaces/srv/validate_mission.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <string>
#include <thread>
#include <vector>

#include "sighthound_orchestration/nervros_executor.hpp"
#include "sighthound_orchestration/sha256.hpp"

namespace
{

using ExecuteMission = nervros_interfaces::action::ExecuteMission;
using RobotState = nervros_interfaces::msg::RobotState;
using namespace std::chrono_literals;

std::string mission(const std::string & body)
{
    return R"(<root BTCPP_format="4" main_tree_to_execute="Mission">
  <BehaviorTree ID="Mission">)"
           + body + R"(</BehaviorTree>
</root>)";
}

const std::string kExplore = mission(R"(
    <Sequence name="mission">
      <Timeout msec="3120000">
        <SubTree ID="ExploreSite" name="s1_ExploreSite" postures="look_up;neutral" keyframe_s="1.3"/>
      </Timeout>
    </Sequence>)");

const std::string kWalk = mission(R"(
    <Sequence name="mission">
      <Timeout msec="240000">
        <SubTree ID="GoToPose" name="s1_GoToPose" station="1.0;2.0;0.5"/>
      </Timeout>
    </Sequence>)");

ExecuteMission::Goal makeGoal(const std::string & xml, std::uint8_t mode)
{
    ExecuteMission::Goal goal;
    goal.mission_id = "test";
    goal.tree_xml = xml;
    goal.tree_sha256 = sighthound_orchestration::sha256Hex(xml);
    goal.mode = mode;
    return goal;
}

/// What one goal produced, as the client saw it.
struct MissionRun
{
    bool accepted = false;
    rclcpp_action::ResultCode code = rclcpp_action::ResultCode::UNKNOWN;
    ExecuteMission::Result::SharedPtr result;
};

/// The executor node, spinning, with a client node beside it.
class Harness
{
public:
    Harness()
    {
        rclcpp::NodeOptions options;
        options.parameter_overrides({
            {"catalog_file", std::string(SIGHTHOUND_CONFIG_DIR) + "/catalog.yaml"},
            {"macros_dir", std::string(SIGHTHOUND_TREES_DIR) + "/library"},
            {"groot2_port", 0},
            {"dry_run_time_scale", 0.0005},
            {"cancel_settle_s", 0.1},
            {"stop_wait_s", 1.5},
            // The followed servers never come up here: past this they are not waited for.
            {"server_discovery_s", 0.05},
            {"stop_action_servers",
             std::vector<std::string>{
                 "/navigate_to_pose:nav2_msgs/action/NavigateToPose",
                 "/spin:nav2_msgs/action/Spin"}},
        });
        executor_node = std::make_shared<sighthound_orchestration::MissionExecutor>(options);
        client_node = std::make_shared<rclcpp::Node>("test_mission_client");
        executor_.add_node(executor_node);
        executor_.add_node(client_node);
        spinner_ = std::jthread([this] { executor_.spin(); });

        client = rclcpp_action::create_client<ExecuteMission>(
            client_node, "/nervros_executor/execute_mission");
        stop = client_node->create_client<nervros_interfaces::srv::StopAll>(
            "/nervros_executor/stop_all");
        validate = client_node->create_client<nervros_interfaces::srv::ValidateMission>(
            "/nervros_executor/validate_mission");
        catalog = client_node->create_client<nervros_interfaces::srv::GetCatalog>(
            "/nervros_executor/get_catalog");
        state_sub = client_node->create_subscription<RobotState>(
            "/nervros_executor/robot_state",
            rclcpp::QoS(1).reliable().transient_local(),
            [this](const RobotState::ConstSharedPtr & msg) {
                const std::lock_guard<std::mutex> lock(state_mutex_);
                state_ = *msg;
                ++states_;
            });
        EXPECT_TRUE(client->wait_for_action_server(20s));
        EXPECT_TRUE(stop->wait_for_service(20s));
        EXPECT_TRUE(validate->wait_for_service(20s));
        EXPECT_TRUE(catalog->wait_for_service(20s));
    }

    ~Harness()
    {
        executor_node->shutdown();
        // Joined here, before the nodes below are destroyed.
        executor_.cancel();
        spinner_.join();
    }

    Harness(const Harness &) = delete;
    Harness & operator=(const Harness &) = delete;
    Harness(Harness &&) = delete;
    Harness & operator=(Harness &&) = delete;

    /// Sends a goal and waits for its result.
    MissionRun execute(const ExecuteMission::Goal & goal)
    {
        MissionRun run;
        std::promise<void> done;
        rclcpp_action::Client<ExecuteMission>::SendGoalOptions options;
        options.goal_response_callback = [&run](const auto & handle) {
            run.accepted = handle != nullptr;
        };
        options.result_callback = [&run, &done](const auto & wrapped) {
            run.code = wrapped.code;
            run.result = wrapped.result;
            done.set_value();
        };
        (void)client->async_send_goal(goal, options);
        EXPECT_EQ(done.get_future().wait_for(60s), std::future_status::ready)
            << "the mission never ended";
        return run;
    }

    /// The newest state, once one satisfies @p condition or the wait runs out.
    template <typename Predicate>
    RobotState stateWhere(Predicate condition)
    {
        const auto end = std::chrono::steady_clock::now() + 10s;
        RobotState last;
        while (std::chrono::steady_clock::now() < end)
        {
            {
                const std::lock_guard<std::mutex> lock(state_mutex_);
                last = state_;
                if (states_ > 0 && condition(last))
                {
                    return last;
                }
            }
            std::this_thread::sleep_for(50ms);
        }
        return last;
    }

    // NOLINTBEGIN(cppcoreguidelines-non-private-member-variables-in-classes,misc-non-private-member-variables-in-classes): the tests call through them
    std::shared_ptr<sighthound_orchestration::MissionExecutor> executor_node;
    rclcpp::Node::SharedPtr client_node;
    rclcpp_action::Client<ExecuteMission>::SharedPtr client;
    rclcpp::Client<nervros_interfaces::srv::StopAll>::SharedPtr stop;
    rclcpp::Client<nervros_interfaces::srv::ValidateMission>::SharedPtr validate;
    rclcpp::Client<nervros_interfaces::srv::GetCatalog>::SharedPtr catalog;
    rclcpp::Subscription<RobotState>::SharedPtr state_sub;
    // NOLINTEND(cppcoreguidelines-non-private-member-variables-in-classes,misc-non-private-member-variables-in-classes)

private:
    rclcpp::executors::MultiThreadedExecutor executor_{rclcpp::ExecutorOptions(), 8};
    std::mutex state_mutex_;
    RobotState state_;
    int states_ = 0;
    std::jthread spinner_;
};

nervros_interfaces::srv::ValidateMission::Response::SharedPtr check(
    Harness & harness, const std::string & xml)
{
    auto request = std::make_shared<nervros_interfaces::srv::ValidateMission::Request>();
    request->tree_xml = xml;
    auto future = harness.validate->async_send_request(request);
    EXPECT_EQ(future.wait_for(30s), std::future_status::ready);
    return future.get();
}

}  // namespace

TEST(NervrosExecutor, ServesTheCatalogItsMacrosAndItsVersion)
{
    const Harness harness;
    auto future = harness.catalog->async_send_request(
        std::make_shared<nervros_interfaces::srv::GetCatalog::Request>());
    ASSERT_EQ(future.wait_for(30s), std::future_status::ready);
    const auto response = future.get();

    const auto json = nlohmann::json::parse(response->catalog_json);
    std::vector<std::string> names;
    for (const auto & skill : json.at("skills"))
    {
        names.push_back(skill.at("name").get<std::string>());
    }
    EXPECT_THAT(
        names,
        ::testing::IsSupersetOf(
            {"ExploreSite", "GoToLadder", "GoToPose", "TurnInPlace", "LookAround", "SetPosture"}));
    EXPECT_FALSE(response->catalog_version.empty());
    EXPECT_EQ(json.at("catalog_version"), response->catalog_version);
    EXPECT_THAT(response->tree_nodes_model_xml, ::testing::HasSubstr("<SubTree ID=\"GoToPose\""));
    EXPECT_THAT(response->tree_nodes_model_xml, ::testing::HasSubstr("<Action ID=\"SetPosture\""));
    EXPECT_FALSE(response->bt_cpp_version.empty());
}

TEST(NervrosExecutor, ValidateAcceptsAOneStepExploreMissionAndGivesItsHash)
{
    Harness harness;

    const auto response = check(harness, kExplore);

    EXPECT_TRUE(response->ok) << response->diagnostics_json;
    EXPECT_EQ(response->tree_sha256, sighthound_orchestration::sha256Hex(kExplore));
    EXPECT_GT(response->worst_case_duration_s, 0.0F);
}

TEST(NervrosExecutor, ValidateRefusesAnUnknownSkillWithADiagnostic)
{
    Harness harness;

    const auto response = check(
        harness,
        mission(R"(<Sequence name="mission"><SubTree ID="Fly" name="s1_Fly"/></Sequence>)"));

    EXPECT_FALSE(response->ok);
    const auto diagnostics = nlohmann::json::parse(response->diagnostics_json);
    ASSERT_FALSE(diagnostics.empty());
    EXPECT_EQ(diagnostics.front().at("code"), "UNKNOWN_MACRO");
    EXPECT_THAT(std::string(diagnostics.front().at("message")), ::testing::HasSubstr("Fly"));
}

TEST(NervrosExecutor, ADryRunOfAWalkSucceedsWithoutMovingAnything)
{
    Harness harness;

    const MissionRun run = harness.execute(makeGoal(kWalk, ExecuteMission::Goal::MODE_DRY_RUN));

    ASSERT_TRUE(run.accepted);
    ASSERT_NE(run.result, nullptr);
    EXPECT_EQ(run.result->outcome, ExecuteMission::Result::OUTCOME_SUCCESS)
        << run.result->failure_reason << " " << run.result->diagnostics_json;
    EXPECT_EQ(run.code, rclcpp_action::ResultCode::SUCCEEDED);
}

TEST(NervrosExecutor, ValidateModeChecksAndLoadsWithoutRunning)
{
    Harness harness;

    const MissionRun run = harness.execute(makeGoal(kWalk, ExecuteMission::Goal::MODE_VALIDATE));

    ASSERT_NE(run.result, nullptr);
    EXPECT_EQ(run.result->outcome, ExecuteMission::Result::OUTCOME_SUCCESS);
}

TEST(NervrosExecutor, RejectsAMissionWhoseHashIsNotTheApprovedOne)
{
    Harness harness;
    ExecuteMission::Goal goal = makeGoal(kWalk, ExecuteMission::Goal::MODE_EXECUTE);
    goal.tree_sha256 = sighthound_orchestration::sha256Hex(kWalk + " ");

    const MissionRun run = harness.execute(goal);

    ASSERT_NE(run.result, nullptr);
    EXPECT_EQ(run.result->outcome, ExecuteMission::Result::OUTCOME_REJECTED);
    EXPECT_THAT(run.result->diagnostics_json, ::testing::HasSubstr("HASH_MISMATCH"));
}

TEST(NervrosExecutor, RefusesAModeItDoesNotKnow)
{
    Harness harness;

    const MissionRun run = harness.execute(makeGoal(kWalk, 9));

    ASSERT_NE(run.result, nullptr);
    EXPECT_EQ(run.result->outcome, ExecuteMission::Result::OUTCOME_REJECTED);
    EXPECT_THAT(run.result->diagnostics_json, ::testing::HasSubstr("BAD_MODE"));
}

TEST(NervrosExecutor, StopAllAnswersWithNothingRunningAndTheStateSaysStopped)
{
    Harness harness;
    auto request = std::make_shared<nervros_interfaces::srv::StopAll::Request>();
    request->reason = "test";

    auto future = harness.stop->async_send_request(request);
    ASSERT_EQ(future.wait_for(30s), std::future_status::ready);
    const auto response = future.get();

    EXPECT_TRUE(response->ok) << response->message;
    EXPECT_THAT(response->message, ::testing::HasSubstr("no mission was running"));
    EXPECT_FALSE(response->state_after.empty());
    const RobotState state = harness.stateWhere([](const RobotState & s) { return s.stopped; });
    EXPECT_TRUE(state.stopped);
    EXPECT_TRUE(state.mission_id.empty());
    EXPECT_FALSE(state.boot_id.empty());
}

TEST(NervrosExecutor, WatchdogLimitIsTheGoalsOwnElseTheWorstCaseWithAMarginNeverPastTheCap)
{
    using sighthound_orchestration::MissionExecutor;

    EXPECT_DOUBLE_EQ(MissionExecutor::watchdogLimitS(100.0, 50.0, 1.2, 3600.0), 100.0);
    EXPECT_DOUBLE_EQ(MissionExecutor::watchdogLimitS(0.0, 50.0, 1.2, 3600.0), 60.0);
    EXPECT_DOUBLE_EQ(MissionExecutor::watchdogLimitS(9000.0, 50.0, 1.2, 3600.0), 3600.0);
    EXPECT_DOUBLE_EQ(MissionExecutor::watchdogLimitS(0.0, 0.0, 1.2, 3600.0), 3600.0);
}

int main(int argc, char ** argv)
{
    // No other thread exists yet.
    // NOLINTNEXTLINE(concurrency-mt-unsafe)
    setenv("ROS_DOMAIN_ID", "78", 1);  // NOLINT(misc-include-cleaner): POSIX setenv, in <cstdlib>
    ::testing::InitGoogleMock(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
