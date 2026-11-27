/**
 * @file test_mission_observer.cpp
 * @brief What the executor learns from a tree as it ticks: events, the running step, the failure.
 *
 * Trees here are built from stand-in leaves, so no ROS graph is involved.
 */

#include <behaviortree_cpp/bt_factory.h>
#include <gmock/gmock.h>

#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>
#include <rclcpp/clock.hpp>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "sighthound_orchestration/leaf_report.hpp"
#include "sighthound_orchestration/mission_observer.hpp"
#include "sighthound_orchestration/mission_validator.hpp"

namespace
{

using sighthound_orchestration::MissionObserver;

/// Fails, and says why, the way a skill leaf does.
class Reporting : public BT::SyncActionNode, public sighthound_orchestration::LeafReport
{
public:
    Reporting(const std::string & name, const BT::NodeConfig & config)
        : BT::SyncActionNode(name, config)
    {}

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<std::string>("why")};
    }

    BT::NodeStatus tick() override
    {
        setFailureText(getInput<std::string>("why").value_or(""));
        return BT::NodeStatus::FAILURE;
    }
};

/// Never finishes on its own.
class Forever : public BT::StatefulActionNode
{
public:
    Forever(const std::string & name, const BT::NodeConfig & config)
        : BT::StatefulActionNode(name, config)
    {}

    static BT::PortsList providedPorts()
    {
        return {};
    }

    BT::NodeStatus onStart() override
    {
        return BT::NodeStatus::RUNNING;
    }
    BT::NodeStatus onRunning() override
    {
        return BT::NodeStatus::RUNNING;
    }
    void onHalted() override {}
};

/// Hangs on its first try; on the next it fails at once, from idle, and says why.
class Flaky : public BT::StatefulActionNode, public sighthound_orchestration::LeafReport
{
public:
    Flaky(const std::string & name, const BT::NodeConfig & config)
        : BT::StatefulActionNode(name, config)
    {}

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<std::string>("why")};
    }

    BT::NodeStatus onStart() override
    {
        if (tries_++ == 0)
        {
            return BT::NodeStatus::RUNNING;
        }
        setFailureText(getInput<std::string>("why").value_or(""));
        return BT::NodeStatus::FAILURE;
    }
    BT::NodeStatus onRunning() override
    {
        return BT::NodeStatus::RUNNING;
    }
    void onHalted() override {}

private:
    int tries_ = 0;
};

struct Rig
{
    BT::BehaviorTreeFactory factory;
    BT::Tree tree;

    Rig()
    {
        factory.registerSimpleAction("Ok", [](BT::TreeNode &) { return BT::NodeStatus::SUCCESS; });
        factory.registerSimpleAction(
            "Nope", [](BT::TreeNode &) { return BT::NodeStatus::FAILURE; });
        factory.registerNodeType<Reporting>("Reporting");
        factory.registerNodeType<Forever>("Forever");
        factory.registerNodeType<Flaky>("Flaky");
    }

    void load(const std::string & mission, const std::string & macros = "")
    {
        if (!macros.empty())
        {
            factory.registerBehaviorTreeFromText(macros);
        }
        tree = factory.createTreeFromText(
            R"(<root BTCPP_format="4" main_tree_to_execute="Mission"><BehaviorTree ID="Mission">)"
            + mission + "</BehaviorTree></root>");
    }

    std::unique_ptr<MissionObserver> watch(
        MissionObserver::Level level, std::function<void(const std::string &)> on_step = {}) const
    {
        return std::make_unique<MissionObserver>(
            tree.rootNode(),
            std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME),
            level,
            std::set<std::string>{"Ok", "Nope", "Reporting", "Forever", "Flaky"},
            std::move(on_step));
    }

    BT::NodeStatus run()
    {
        BT::NodeStatus status = BT::NodeStatus::RUNNING;
        for (int i = 0; i < 200 && status == BT::NodeStatus::RUNNING; ++i)
        {
            status = tree.tickOnce();
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        return status;
    }
};

const char * const kMacro = R"(<root BTCPP_format="4"><BehaviorTree ID="Macro">
  <Sequence name="inside"><Ok name="first"/><Ok name="second"/></Sequence></BehaviorTree></root>)";

std::vector<std::string> namesOf(const std::vector<nervros_interfaces::msg::NodeEvent> & events)
{
    std::vector<std::string> names;
    names.reserve(events.size());
    for (const auto & event : events)
    {
        names.push_back(event.name);
    }
    return names;
}

}  // namespace

TEST(StepIds, ComeFromANamePlannersUse)
{
    using sighthound_orchestration::stepIdOf;
    EXPECT_EQ(stepIdOf("s1_PickObject"), "s1");
    EXPECT_EQ(stepIdOf("s12_GoToPose"), "s12");
    for (const char * name :
         {"", "s", "s_x", "s1", "s1x", "x1_a", "S1_a", "1_a", "Sequence", "s1a_b"})
    {
        EXPECT_EQ(stepIdOf(name), "") << name;
    }
}

TEST(StepIds, AreTheFirstOneOnAPath)
{
    using sighthound_orchestration::stepOfPath;
    EXPECT_EQ(stepOfPath("s3_Pick/pick_the_object"), "s3");
    EXPECT_EQ(stepOfPath("s10_Place/inside/Sequence::7"), "s10");
    EXPECT_EQ(stepOfPath("Timeout::4"), "");
    EXPECT_EQ(stepOfPath("mission"), "");
    EXPECT_EQ(stepOfPath(""), "");
}

TEST(MissionObserver, KeepsStepsAndSkillLeavesAtTheStepLevel)
{
    Rig rig;
    rig.load(
        R"(<Sequence name="mission"><SubTree ID="Macro" name="s1_Macro"/></Sequence>)", kMacro);
    auto observer = rig.watch(MissionObserver::Level::kSteps);

    EXPECT_EQ(rig.run(), BT::NodeStatus::SUCCESS);

    const auto events = observer->takeEvents();
    EXPECT_THAT(namesOf(events), ::testing::Contains("s1_Macro"));
    EXPECT_THAT(namesOf(events), ::testing::Contains("first"));
    EXPECT_THAT(namesOf(events), ::testing::Not(::testing::Contains("mission")))
        << "a control node is not a step";
    EXPECT_THAT(namesOf(events), ::testing::Not(::testing::Contains("inside")));
    const auto step =
        std::ranges::find(events, "s1_Macro", &nervros_interfaces::msg::NodeEvent::name);
    ASSERT_NE(step, events.end());
    EXPECT_EQ(step->registration_id, "SubTree");
    EXPECT_EQ(step->path, "s1_Macro");
    EXPECT_EQ(step->prev_status, 0U) << "IDLE";
    EXPECT_EQ(step->status, 1U) << "RUNNING";
}

TEST(MissionObserver, KeepsEveryNodeAtTheAllLevel)
{
    Rig rig;
    rig.load(
        R"(<Sequence name="mission"><SubTree ID="Macro" name="s1_Macro"/></Sequence>)", kMacro);
    auto observer = rig.watch(MissionObserver::Level::kAll);

    rig.run();

    EXPECT_THAT(
        namesOf(observer->takeEvents()),
        ::testing::IsSupersetOf({"mission", "s1_Macro", "inside", "first", "second"}));
}

TEST(MissionObserver, ReportsAHaltButNotAReset)
{
    Rig rig;
    rig.load(R"(<Sequence name="mission"><Ok name="quick"/><Forever name="long"/></Sequence>)");
    auto observer = rig.watch(MissionObserver::Level::kSteps);

    rig.tree.tickOnce();
    rig.tree.tickOnce();
    rig.tree.haltTree();

    const auto events = observer->takeEvents();
    const auto halted = std::ranges::find_if(
        events, [](const auto & e) { return e.name == "long" && e.status == 0; });
    ASSERT_NE(halted, events.end()) << "the halted node must show RUNNING to IDLE";
    EXPECT_EQ(halted->prev_status, 1U);
    const auto reset = std::ranges::find_if(
        events, [](const auto & e) { return e.name == "quick" && e.status == 0; });
    EXPECT_EQ(reset, events.end()) << "SUCCESS to IDLE is BehaviorTree.CPP tidying up, not news";
}

TEST(MissionObserver, KnowsWhatIsRunningAndWhichStepStartedLast)
{
    Rig rig;
    rig.load(
        R"(<Sequence name="mission"><SubTree ID="Macro" name="s1_Macro"/><SubTree ID="Macro" name="s2_Macro"/><Forever name="long"/></Sequence>)",
        kMacro);
    std::vector<std::string> steps;
    auto observer = rig.watch(MissionObserver::Level::kSteps, [&steps](const std::string & step) {
        steps.push_back(step);
    });

    rig.tree.tickOnce();

    EXPECT_THAT(steps, ::testing::ElementsAre("s1_Macro", "s2_Macro"));
    EXPECT_EQ(observer->currentStep(), "s2_Macro");
    EXPECT_THAT(observer->running(), ::testing::Contains("long"));
    EXPECT_THAT(observer->running(), ::testing::Not(::testing::Contains("s1_Macro")))
        << "it finished";
}

TEST(MissionObserver, TheFailureIsTheLastLeafThatFailedBeforeTheTreeDid)
{
    Rig rig;
    // The first failure is made optional; the mission ends on the second.
    rig.load(R"(<Sequence><ForceSuccess><Reporting name="optional" why="first"/></ForceSuccess>
                          <Reporting name="fatal" why="second"/></Sequence>)");
    auto observer = rig.watch(MissionObserver::Level::kSteps);

    EXPECT_EQ(rig.run(), BT::NodeStatus::FAILURE);

    ASSERT_TRUE(observer->failure().has_value());
    const auto failure = observer->failure().value_or(sighthound_orchestration::Failure{});
    EXPECT_EQ(failure.path, "fatal");
    EXPECT_EQ(failure.reason, "second");
    EXPECT_FALSE(failure.timed_out);
}

TEST(MissionObserver, ARetriedFailureThatRecoveredIsNotTheMissionsFailure)
{
    Rig rig;
    rig.load(R"(<Sequence><Fallback><Reporting name="flaky" why="once"/><Ok name="fine"/></Fallback>
                          <Nope name="last"/></Sequence>)");
    auto observer = rig.watch(MissionObserver::Level::kSteps);

    rig.run();

    ASSERT_TRUE(observer->failure().has_value());
    const auto failure = observer->failure().value_or(sighthound_orchestration::Failure{});
    EXPECT_EQ(failure.path, "last");
    EXPECT_EQ(failure.reason, "last failed") << "no words from the leaf: say which one";
}

TEST(MissionObserver, FindsTheStepOfAFailureFromItsPath)
{
    Rig rig;
    rig.load(
        R"(<Sequence><SubTree ID="Boom" name="s2_Boom"/></Sequence>)",
        R"(<root BTCPP_format="4"><BehaviorTree ID="Boom">
        <Sequence><Ok name="fine"/><Reporting name="broke" why="the grasp missed"/></Sequence></BehaviorTree></root>)");
    auto observer = rig.watch(MissionObserver::Level::kSteps);

    rig.run();

    ASSERT_TRUE(observer->failure().has_value());
    const auto failure = observer->failure().value_or(sighthound_orchestration::Failure{});
    EXPECT_EQ(failure.path, "s2_Boom/broke");
    EXPECT_EQ(failure.step, "s2");
    EXPECT_EQ(failure.reason, "the grasp missed");
}

TEST(MissionObserver, ATimeoutThatGivesUpIsTheFailureAndKnowsItsStep)
{
    Rig rig;
    // The step's own Timeout has no name and no step in its path; the step is what it wraps.
    rig.load(
        R"(<Timeout msec="60"><SubTree ID="Hang" name="s3_Hang"/></Timeout>)",
        R"(<root BTCPP_format="4"><BehaviorTree ID="Hang"><Forever name="stuck"/></BehaviorTree></root>)");
    auto observer = rig.watch(MissionObserver::Level::kSteps);

    EXPECT_EQ(rig.run(), BT::NodeStatus::FAILURE);

    ASSERT_TRUE(observer->failure().has_value());
    const auto failure = observer->failure().value_or(sighthound_orchestration::Failure{});
    EXPECT_TRUE(failure.timed_out);
    EXPECT_EQ(failure.step, "s3");
    EXPECT_THAT(failure.reason, ::testing::StartsWith("timed out after"));
}

TEST(MissionObserver, ATimeoutThatOnlyPassesOnItsChildsFailureIsNotATimeout)
{
    Rig rig;
    rig.load(
        R"(<Sequence><Timeout msec="5000"><Reporting name="leaf" why="the grasp missed"/></Timeout></Sequence>)");
    auto observer = rig.watch(MissionObserver::Level::kSteps);

    EXPECT_EQ(rig.run(), BT::NodeStatus::FAILURE);

    ASSERT_TRUE(observer->failure().has_value());
    const auto failure = observer->failure().value_or(sighthound_orchestration::Failure{});
    EXPECT_EQ(failure.path, "leaf") << "the leaf, not the Timeout that carried its failure up";
    EXPECT_FALSE(failure.timed_out);
    EXPECT_EQ(failure.reason, "the grasp missed");
}

TEST(MissionObserver, AnOptionalStepThatRanOutOfTimeFailedAndSaysSo)
{
    Rig rig;
    rig.load(
        R"(<ForceSuccess><Timeout msec="60"><SubTree ID="Hang" name="s2_Hang"/></Timeout></ForceSuccess>)",
        R"(<root BTCPP_format="4"><BehaviorTree ID="Hang"><Forever name="stuck"/></BehaviorTree></root>)");
    auto observer = rig.watch(MissionObserver::Level::kSteps);

    EXPECT_EQ(rig.run(), BT::NodeStatus::SUCCESS) << "optional: the mission goes on";

    const auto events = observer->takeEvents();
    const auto failed = std::ranges::find_if(
        events, [](const auto & e) { return e.name == "s2_Hang" && e.status == 3U; });
    ASSERT_NE(failed, events.end()) << "a halt alone would leave the step with no end";
    EXPECT_EQ(failed->prev_status, 1U);
}

TEST(MissionObserver, ARetryThatFailsAtOnceIsNoTimeoutOfTheTryBefore)
{
    Rig rig;
    // The first try runs out of time; the second fails straight from idle, as with no server.
    rig.load(
        R"(<RetryUntilSuccessful num_attempts="2"><Timeout msec="60"><Flaky name="leaf" why="no server"/></Timeout></RetryUntilSuccessful>)");
    auto observer = rig.watch(MissionObserver::Level::kSteps);

    EXPECT_EQ(rig.run(), BT::NodeStatus::FAILURE);

    ASSERT_TRUE(observer->failure().has_value());
    const auto failure = observer->failure().value_or(sighthound_orchestration::Failure{});
    EXPECT_FALSE(failure.timed_out) << "the second try failed by itself";
    EXPECT_EQ(failure.reason, "no server");
}

int main(int argc, char ** argv)
{
    ::testing::InitGoogleMock(&argc, argv);
    return RUN_ALL_TESTS();
}
