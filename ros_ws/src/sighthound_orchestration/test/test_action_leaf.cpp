/**
 * @file test_action_leaf.cpp
 * @brief The action-leaf base and SetPosture against a stand-in adapter, WaitForQueues against
 *        stand-in detectors, and NavigateToPose with the robot already at its goal.
 *
 * Driven the way sighthound_bt_executor runs them: the tree on this thread, the executor on
 * another.
 */

#include <behaviortree_cpp/bt_factory.h>
#include <gmock/gmock.h>

#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sighthound_msgs/action/set_posture.hpp>
#include <sighthound_msgs/srv/ladder_viewpoints.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <stop_token>
#include <string>
#include <thread>
#include <utility>

#include "sighthound_orchestration/leaf_report.hpp"
#include "sighthound_orchestration/registration.hpp"
#include "sighthound_orchestration/ros_action_node.hpp"
#include "sighthound_orchestration/skills/motion_leaves.hpp"

namespace
{

// NOLINTBEGIN(misc-const-correctness): clang-tidy 18 calls variables this file assigns (at, i)
// const-able, with no parse error to blame.

using SetPostureAction = sighthound_msgs::action::SetPosture;
using GoalHandle = rclcpp_action::ServerGoalHandle<SetPostureAction>;

/// How long an accepted goal stays in flight. Non-zero, so the leaf ticks at least once with the
/// goal accepted but unfinished.
constexpr auto kGoalDuration = std::chrono::milliseconds(300);

/// Spins an executor on a thread of its own, stopped and joined however the test ends, so a throw
/// fails one test instead of terminating the binary.
class Spinner
{
public:
    explicit Spinner(rclcpp::executors::SingleThreadedExecutor & executor)
        : thread_([&executor](const std::stop_token & stop) {
            while (rclcpp::ok() && !stop.stop_requested())
            {
                executor.spin_once(std::chrono::milliseconds(10));
            }
        })
    {}

    /// Ends the spinning now, before the executor's nodes are removed.
    void stop()
    {
        thread_.request_stop();
        if (thread_.joinable())
        {
            thread_.join();
        }
    }

private:
    std::jthread thread_;
};

/// Answers one goal the way the test asked, and finishes it on a timer.
class FakeAdapter
{
public:
    FakeAdapter(rclcpp::Node::SharedPtr node, bool accept, bool settle) : node_(std::move(node))
    {
        server_ = rclcpp_action::create_server<SetPostureAction>(
            node_,
            "/adapter/set_posture",
            [this, accept](
                const rclcpp_action::GoalUUID &,
                const std::shared_ptr<const SetPostureAction::Goal> & goal) {
                preset_ = goal->preset;
                return accept ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE
                              : rclcpp_action::GoalResponse::REJECT;
            },
            [](const std::shared_ptr<GoalHandle> &) {
                return rclcpp_action::CancelResponse::ACCEPT;
            },
            [this, settle](const std::shared_ptr<GoalHandle> & handle) {
                pending_ = handle;
                finish_ = node_->create_wall_timer(kGoalDuration, [this, settle] {
                    finish_->cancel();
                    auto result = std::make_shared<SetPostureAction::Result>();
                    result->settled = settle;
                    result->message = settle ? "" : "the robot is walking";
                    pending_->succeed(result);
                });
            });
    }

    /// The preset of the last goal the server was offered.
    [[nodiscard]] std::string preset() const
    {
        return preset_;
    }

private:
    rclcpp::Node::SharedPtr node_;
    rclcpp_action::Server<SetPostureAction>::SharedPtr server_;
    std::shared_ptr<GoalHandle> pending_;
    rclcpp::TimerBase::SharedPtr finish_;
    std::string preset_;
};

struct Outcome
{
    BT::NodeStatus status = BT::NodeStatus::RUNNING;
    std::string failure;
    std::string preset;
};

/// Ticks a one-leaf SetPosture tree to completion, or gives up and returns RUNNING.
Outcome runSetPosture(bool server_accepts, bool server_settles)
{
    auto server_node = std::make_shared<rclcpp::Node>("test_action_leaf_server");
    auto tree_node = std::make_shared<rclcpp::Node>("test_action_leaf_client");
    FakeAdapter server(server_node, server_accepts, server_settles);

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(server_node);
    executor.add_node(tree_node);
    Spinner spinner(executor);

    Outcome outcome;
    {
        BT::BehaviorTreeFactory factory;
        sighthound_orchestration::RosContext context{tree_node};
        sighthound_orchestration::registerSkillNodes(factory, context);
        BT::Tree tree = factory.createTreeFromText(
            R"(<root BTCPP_format="4"><BehaviorTree ID="M">
                 <SetPosture preset="look_up" server_timeout_s="20.0"/>
               </BehaviorTree></root>)");

        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
        while (outcome.status == BT::NodeStatus::RUNNING
               && std::chrono::steady_clock::now() < deadline)
        {
            outcome.status = tree.tickOnce();
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        const auto * report = dynamic_cast<const sighthound_orchestration::LeafReport *>(
            tree.subtrees.front()->nodes.front().get());
        outcome.failure = report != nullptr ? report->failureText() : "(not a report)";
    }

    spinner.stop();
    executor.remove_node(tree_node);
    executor.remove_node(server_node);
    outcome.preset = server.preset();
    return outcome;
}

/// Runs a WaitForQueues leaf over @p topics (empty: found on the graph) while a stand-in detector
/// latches @p count on its queue.
BT::NodeStatus waitForQueue(
    std::uint32_t count,
    const std::string & timeout_s,
    const std::string & topics = "/detector_test/queue")
{
    auto detector = std::make_shared<rclcpp::Node>("test_fake_queue");
    auto tree_node = std::make_shared<rclcpp::Node>("test_wait_for_queues_client");
    auto queue = detector->create_publisher<std_msgs::msg::UInt32>(
        "/detector_test/queue", rclcpp::QoS(1).reliable().transient_local());
    std_msgs::msg::UInt32 msg;
    msg.data = count;
    queue->publish(msg);
    // The leaf finds an unlisted queue on the graph, which learns of the publisher a moment later.
    for (int i = 0;
         i < 250 && !tree_node->get_topic_names_and_types().contains("/detector_test/queue");
         ++i)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(detector);
    executor.add_node(tree_node);
    Spinner spinner(executor);

    BT::NodeStatus status = BT::NodeStatus::IDLE;
    {
        BT::BehaviorTreeFactory factory;
        sighthound_orchestration::RosContext context{tree_node};
        sighthound_orchestration::registerSkillNodes(factory, context);
        BT::Tree tree = factory.createTreeFromText(
            R"(<root BTCPP_format="4"><BehaviorTree ID="M">
                 <WaitForQueues topics=")"
            + topics + R"(" timeout_s=")" + timeout_s + R"("/>
               </BehaviorTree></root>)");
        status = BT::NodeStatus::RUNNING;
        while (status == BT::NodeStatus::RUNNING)
        {
            status = tree.tickOnce();
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }

    spinner.stop();
    executor.remove_node(tree_node);
    executor.remove_node(detector);
    return status;
}

/// Starts a WaitForQueues leaf over the detector queues found on the graph while one detector
/// holds 3, then brings up a second detector holding 5 and lets the first drain. Returns how the
/// leaf ends and what it says.
std::pair<BT::NodeStatus, std::string> waitForALateDetector()
{
    auto first = std::make_shared<rclcpp::Node>("test_first_detector");
    auto second = std::make_shared<rclcpp::Node>("test_second_detector");
    auto tree_node = std::make_shared<rclcpp::Node>("test_late_detector_client");
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    const auto first_queue =
        first->create_publisher<std_msgs::msg::UInt32>("/detector_first/queue", latched);
    std_msgs::msg::UInt32 msg;
    msg.data = 3;
    first_queue->publish(msg);
    const auto seen = [&tree_node](const std::string & topic) {
        for (int i = 0; i < 250 && !tree_node->get_topic_names_and_types().contains(topic); ++i)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    };
    seen("/detector_first/queue");

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(first);
    executor.add_node(second);
    executor.add_node(tree_node);
    Spinner spinner(executor);

    BT::NodeStatus status = BT::NodeStatus::RUNNING;
    std::string failure;
    {
        BT::BehaviorTreeFactory factory;
        sighthound_orchestration::RosContext context{tree_node};
        sighthound_orchestration::registerSkillNodes(factory, context);
        BT::Tree tree = factory.createTreeFromText(
            R"(<root BTCPP_format="4"><BehaviorTree ID="M">
                 <WaitForQueues timeout_s="1.5"/>
               </BehaviorTree></root>)");
        const auto tick = [&tree, &status] {
            status = tree.tickOnce();
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        };
        for (int i = 0; i < 5; ++i)
        {
            tick();
        }
        const auto second_queue =
            second->create_publisher<std_msgs::msg::UInt32>("/detector_second/queue", latched);
        msg.data = 5;
        second_queue->publish(msg);
        seen("/detector_second/queue");
        for (int i = 0; i < 5; ++i)
        {
            tick();
        }
        msg.data = 0;
        first_queue->publish(msg);
        while (status == BT::NodeStatus::RUNNING)
        {
            tick();
        }
        const auto * report = dynamic_cast<const sighthound_orchestration::LeafReport *>(
            tree.subtrees.front()->nodes.front().get());
        failure = report != nullptr ? report->failureText() : "(not a report)";
    }

    spinner.stop();
    executor.remove_node(tree_node);
    executor.remove_node(second);
    executor.remove_node(first);
    return {status, failure};
}

/// Runs a NavigateToPose leaf to @p goal with no Nav2 to ask, while TF has the robot at (1, 2).
BT::NodeStatus navigateWithoutNav2(const std::string & goal, const std::string & arrived_within_m)
{
    auto robot = std::make_shared<rclcpp::Node>("test_robot_pose");
    auto tree_node = std::make_shared<rclcpp::Node>("test_navigate_client");
    tf2_ros::StaticTransformBroadcaster broadcaster(robot);
    geometry_msgs::msg::TransformStamped at;
    at.header.frame_id = "map";
    at.child_frame_id = "base_footprint";
    at.transform.translation.x = 1.0;
    at.transform.translation.y = 2.0;
    at.transform.rotation.w = 1.0;
    broadcaster.sendTransform(at);
    // The leaves' TF buffer hears of the pose a moment after it is sent.
    const auto tf = sighthound_orchestration::sharedTf(tree_node);
    for (int i = 0; i < 250 && !tf->canTransform("map", "base_footprint", tf2::TimePointZero); ++i)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    BT::BehaviorTreeFactory factory;
    sighthound_orchestration::RosContext context{tree_node};
    sighthound_orchestration::registerSkillNodes(factory, context);
    BT::Tree tree = factory.createTreeFromText(
        R"(<root BTCPP_format="4"><BehaviorTree ID="M"><NavigateToPose goal=")" + goal
        + R"(" arrived_within_m=")" + arrived_within_m
        + R"(" server_timeout_s="0.3"/></BehaviorTree></root>)");
    BT::NodeStatus status = BT::NodeStatus::RUNNING;
    while (status == BT::NodeStatus::RUNNING)
    {
        status = tree.tickOnce();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return status;
}

/// Builds a one-leaf tree over @p leaf_xml whose leaves may look at @p stop and @p gate, and keeps
/// the node alive.
struct StopRig
{
    rclcpp::Node::SharedPtr node = std::make_shared<rclcpp::Node>("test_stop_gate");
    BT::BehaviorTreeFactory factory;
    BT::Tree tree;
    std::atomic<bool> stop{false};
    sighthound_orchestration::PauseGate gate;

    explicit StopRig(const std::string & leaf_xml)
    {
        sighthound_orchestration::RosContext context{node, &stop, &gate};
        sighthound_orchestration::registerSkillNodes(factory, context);
        tree = factory.createTreeFromText(
            R"(<root BTCPP_format="4"><BehaviorTree ID="M">)" + leaf_xml
            + "</BehaviorTree></root>");
    }

    /// What the only leaf says about why it failed.
    [[nodiscard]] std::string failureText() const
    {
        const auto * report = dynamic_cast<const sighthound_orchestration::LeafReport *>(
            tree.subtrees.front()->nodes.front().get());
        return report != nullptr ? report->failureText() : "(not a report)";
    }
};

/// A ladder index that answers every /test_viewpoints call with two views' stations, each with
/// a second choice: stations 0 and 1 serve views 0 and 1, 2 and 3 are their alternates.
class FakeViewpoints
{
public:
    FakeViewpoints()
    {
        using Srv = sighthound_msgs::srv::LadderViewpoints;
        service_ = node->create_service<Srv>(
            "/test_viewpoints",
            [](const Srv::Request::SharedPtr &, const Srv::Response::SharedPtr & response) {
                for (int k = 0; k < 4; ++k)
                {
                    sighthound_msgs::msg::Viewpoint v;
                    v.pose.header.frame_id = "map";
                    v.pose.pose.position.x = k;
                    v.pose.pose.orientation.w = 1.0;
                    v.postures = {"neutral"};
                    v.bearing_rad = k % 2 == 0 ? 0.0F : 1.5708F;
                    v.target = static_cast<std::uint8_t>(k % 2);
                    v.alternate = k >= 2;
                    response->stations.push_back(v);
                }
                response->success = true;
            });
    }

    // NOLINTNEXTLINE(cppcoreguidelines-non-private-member-variables-in-classes,misc-non-private-member-variables-in-classes): the test spins it
    rclcpp::Node::SharedPtr node = std::make_shared<rclcpp::Node>("test_fake_viewpoints");

private:
    rclcpp::Service<sighthound_msgs::srv::LadderViewpoints>::SharedPtr service_;
};

/// A ladder index whose first answer is one station, and every later one adds the close view of
/// the ladder's label: its model was named in between.
class LateLabelViewpoints
{
public:
    LateLabelViewpoints()
    {
        using Srv = sighthound_msgs::srv::LadderViewpoints;
        service_ = node->create_service<Srv>(
            "/test_late_label",
            [this](const Srv::Request::SharedPtr &, const Srv::Response::SharedPtr & response) {
                sighthound_msgs::msg::Viewpoint ring;
                ring.pose.header.frame_id = "map";
                ring.pose.pose.orientation.w = 1.0;
                ring.postures = {"neutral"};
                response->stations.push_back(ring);
                if (calls_++ > 0)
                {
                    sighthound_msgs::msg::Viewpoint label = ring;
                    label.pose.pose.position.x = 2.0;
                    label.target = 255;
                    label.label = true;
                    response->stations.push_back(label);
                }
                response->success = true;
            });
    }

    // NOLINTNEXTLINE(cppcoreguidelines-non-private-member-variables-in-classes,misc-non-private-member-variables-in-classes): the test spins it
    rclcpp::Node::SharedPtr node = std::make_shared<rclcpp::Node>("test_late_label_viewpoints");

private:
    int calls_ = 0;
    rclcpp::Service<sighthound_msgs::srv::LadderViewpoints>::SharedPtr service_;
};

/// Ticks a NextStation tree until it is done with one tick's work; returns its status.
BT::NodeStatus tickNextStation(BT::Tree & tree)
{
    BT::NodeStatus status = BT::NodeStatus::RUNNING;
    while (status == BT::NodeStatus::RUNNING)
    {
        status = tree.tickOnce();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return status;
}

// NOLINTEND(misc-const-correctness)

}  // namespace

TEST(NextStation, HandsOnAPausedStationAgainAndASecondChoiceOnlyForAViewNotReached)
{
    const FakeViewpoints index;
    auto tree_node = std::make_shared<rclcpp::Node>("test_next_station");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(index.node);
    executor.add_node(tree_node);
    Spinner spinner(executor);
    {
        BT::BehaviorTreeFactory factory;
        const sighthound_orchestration::RosContext context{tree_node};
        sighthound_orchestration::registerSkillNodes(factory, context);
        BT::Tree tree = factory.createTreeFromText(
            R"(<root BTCPP_format="4"><BehaviorTree ID="M">
                 <NextStation ladder="L1" service="/test_viewpoints" goal="{goal}" yaw="{yaw}"
                              along_m="{along_m}" postures="{postures}" station="{station}"
                              outcome="{outcome}" reached="{reached}" finished="{finished}"/>
               </BehaviorTree></root>)");
        auto board = tree.rootBlackboard();
        board->set("reached", false);
        const auto station = [&board] {
            return board->get<int>("station");
        };

        ASSERT_EQ(tickNextStation(tree), BT::NodeStatus::SUCCESS);
        EXPECT_EQ(station(), 0);
        // A pause halted it: the same station again.
        board->set("finished", false);
        ASSERT_EQ(tickNextStation(tree), BT::NodeStatus::SUCCESS);
        EXPECT_EQ(station(), 0);
        // Not reached: on to view 1, whose station is reached.
        board->set("finished", true);
        board->set("reached", false);
        ASSERT_EQ(tickNextStation(tree), BT::NodeStatus::SUCCESS);
        EXPECT_EQ(station(), 1);
        board->set("reached", true);
        // View 0's second choice, then not view 1's: it was reached.
        ASSERT_EQ(tickNextStation(tree), BT::NodeStatus::SUCCESS);
        EXPECT_EQ(station(), 2);
        board->set("reached", false);
        EXPECT_EQ(tickNextStation(tree), BT::NodeStatus::FAILURE);
        EXPECT_EQ(board->get<std::string>("outcome"), "done");
        const auto * report = dynamic_cast<const sighthound_orchestration::LeafReport *>(
            tree.subtrees.front()->nodes.front().get());
        ASSERT_NE(report, nullptr);
        EXPECT_THAT(
            report->failureText(), ::testing::HasSubstr("never reached a view at bearing 0"));
    }
    spinner.stop();
    executor.remove_node(tree_node);
    executor.remove_node(index.node);
}

TEST(NextStation, AsksOnceMoreForTheLabelsViewAfterTheLastStation)
{
    const LateLabelViewpoints index;
    auto tree_node = std::make_shared<rclcpp::Node>("test_next_station_label");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(index.node);
    executor.add_node(tree_node);
    Spinner spinner(executor);
    {
        BT::BehaviorTreeFactory factory;
        const sighthound_orchestration::RosContext context{tree_node};
        sighthound_orchestration::registerSkillNodes(factory, context);
        BT::Tree tree = factory.createTreeFromText(
            R"(<root BTCPP_format="4"><BehaviorTree ID="M">
                 <NextStation ladder="L1" service="/test_late_label" goal="{goal}" yaw="{yaw}"
                              along_m="{along_m}" postures="{postures}" station="{station}"
                              purpose="{purpose}" outcome="{outcome}" reached="{reached}"
                              finished="{finished}"/>
               </BehaviorTree></root>)");
        auto board = tree.rootBlackboard();
        board->set("reached", true);
        ASSERT_EQ(tickNextStation(tree), BT::NodeStatus::SUCCESS);
        EXPECT_EQ(board->get<std::string>("purpose"), "ring");
        // The first answer had no label view; the second, after the ring, has one.
        ASSERT_EQ(tickNextStation(tree), BT::NodeStatus::SUCCESS);
        EXPECT_EQ(board->get<std::string>("purpose"), "label");
        EXPECT_EQ(board->get<int>("station"), 1);
        // Handed on once: the loop then ends.
        EXPECT_EQ(tickNextStation(tree), BT::NodeStatus::FAILURE);
        EXPECT_EQ(board->get<std::string>("outcome"), "done");
    }
    spinner.stop();
    executor.remove_node(tree_node);
    executor.remove_node(index.node);
}

TEST(SetPosture, SucceedsWhenTheAdapterReportsTheAttitudeSettled)
{
    const Outcome outcome = runSetPosture(true, true);

    EXPECT_EQ(outcome.status, BT::NodeStatus::SUCCESS);
    EXPECT_EQ(outcome.preset, "look_up");
}

TEST(SetPosture, FailsWithTheAdaptersReasonWhenItDoesNotSettle)
{
    // A succeeded goal can still carry a posture that was not held.
    const Outcome outcome = runSetPosture(true, false);

    EXPECT_EQ(outcome.status, BT::NodeStatus::FAILURE);
    EXPECT_THAT(outcome.failure, ::testing::HasSubstr("the robot is walking"));
}

TEST(SetPosture, ARejectedGoalFailsTheLeafRatherThanRunningForever)
{
    const Outcome outcome = runSetPosture(false, true);

    EXPECT_EQ(outcome.status, BT::NodeStatus::FAILURE);
    EXPECT_THAT(outcome.failure, ::testing::HasSubstr("rejected"));
}

TEST(NavigateToPose, SucceedsWithoutNav2WhenAlreadyThere)
{
    EXPECT_EQ(navigateWithoutNav2("1.2;2.1;0.0", "0.5"), BT::NodeStatus::SUCCESS);
    // Further off, or with no radius, it asks Nav2, which is not there.
    EXPECT_EQ(navigateWithoutNav2("3.0;2.0;0.0", "0.5"), BT::NodeStatus::FAILURE);
    EXPECT_EQ(navigateWithoutNav2("1.2;2.1;0.0", "0.0"), BT::NodeStatus::FAILURE);
}

TEST(WaitForQueues, SucceedsOnceEveryQueueReadsZero)
{
    EXPECT_EQ(waitForQueue(0, "5.0"), BT::NodeStatus::SUCCESS);
}

TEST(WaitForQueues, FailsWhenAQueueStaysNotEmpty)
{
    EXPECT_EQ(waitForQueue(3, "1.0"), BT::NodeStatus::FAILURE);
}

TEST(WaitForQueues, WaitsForTheDetectorsOnTheGraphWhenNoneAreListed)
{
    // Failing on a full queue shows it was found: with none found the leaf succeeds at once.
    EXPECT_EQ(waitForQueue(3, "1.0", ""), BT::NodeStatus::FAILURE);
    EXPECT_EQ(waitForQueue(0, "5.0", ""), BT::NodeStatus::SUCCESS);
}

TEST(WaitForQueues, CountsADetectorThatAppearsAfterTheFirstWasFound)
{
    // The first queue drains while the second still holds 5: succeeding then would mean the leaf
    // never looked for the second.
    const auto [status, failure] = waitForALateDetector();
    EXPECT_EQ(status, BT::NodeStatus::FAILURE);
    EXPECT_THAT(failure, ::testing::HasSubstr("/detector_second/queue"));
}

TEST(WaitForQueues, FailsForATopicThatNeverPublishes)
{
    // A detector that is down has no reading, which is not an empty queue.
    StopRig rig(R"(<WaitForQueues topics="/no_such_queue" timeout_s="0.5"/>)");

    BT::NodeStatus status = BT::NodeStatus::RUNNING;
    const auto start = std::chrono::steady_clock::now();
    while (status == BT::NodeStatus::RUNNING)
    {
        status = rig.tree.tickOnce();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    EXPECT_EQ(status, BT::NodeStatus::FAILURE);
    EXPECT_GE(std::chrono::steady_clock::now() - start, std::chrono::milliseconds(450));
    EXPECT_THAT(rig.failureText(), ::testing::HasSubstr("no reading"));
}

TEST(StopGate, AnActionLeafRefusesToStartOnceTheMissionIsWindingDown)
{
    StopRig rig(R"(<SetPosture preset="look_up" server_timeout_s="30.0"/>)");
    rig.stop = true;

    const auto start = std::chrono::steady_clock::now();
    EXPECT_EQ(rig.tree.tickOnce(), BT::NodeStatus::FAILURE);
    EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(1));
    EXPECT_EQ(rig.failureText(), "stopped");
}

TEST(StopGate, AServiceLeafStartsNoCallOnceTheMissionIsWindingDown)
{
    StopRig rig(R"(<SaveWorld timeout_s="30.0"/>)");
    rig.stop = true;

    EXPECT_EQ(rig.tree.tickOnce(), BT::NodeStatus::FAILURE);
    EXPECT_EQ(rig.failureText(), "stopped");
}

TEST(PauseGate, AServiceLeafWaitsWhileTheMissionIsPaused)
{
    StopRig rig(R"(<ClearCostmaps timeout_s="1.0"/>)");
    rig.gate.close();

    EXPECT_EQ(rig.tree.tickOnce(), BT::NodeStatus::RUNNING);
    EXPECT_EQ(rig.tree.tickOnce(), BT::NodeStatus::RUNNING);
    rig.tree.haltTree();
}

TEST(ServiceLeaf, ReportViewpointWithoutItsViewpointFailsAndSaysSo)
{
    StopRig rig(R"(<ReportViewpoint/>)");

    EXPECT_EQ(rig.tree.tickOnce(), BT::NodeStatus::FAILURE);
    EXPECT_THAT(rig.failureText(), ::testing::HasSubstr("viewpoint_id"));
}

int main(int argc, char ** argv)
{
    // No other thread exists yet.
    // NOLINTNEXTLINE(concurrency-mt-unsafe)
    setenv("ROS_DOMAIN_ID", "79", 1);  // NOLINT(misc-include-cleaner): POSIX setenv, in <cstdlib>
    ::testing::InitGoogleMock(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
