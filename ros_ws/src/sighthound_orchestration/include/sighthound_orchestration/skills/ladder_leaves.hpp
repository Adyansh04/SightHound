#ifndef SIGHTHOUND_ORCHESTRATION_SKILLS_LADDER_LEAVES_HPP
#define SIGHTHOUND_ORCHESTRATION_SKILLS_LADDER_LEAVES_HPP

/**
 * @file ladder_leaves.hpp
 * @brief BT leaves for inspecting a ladder: a view for its local fit, the stations round it, and
 *        the evidence of a view.
 *
 * The perception and inspection servers only look and record; NavigateToPose, TurnTo and
 * SetPosture move the robot, so the tree stays the one thing commanding the base.
 */

#include <cstddef>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sighthound_msgs/action/capture_evidence.hpp>
#include <sighthound_msgs/action/observe_ladder.hpp>
#include <sighthound_msgs/msg/ladder.hpp>
#include <sighthound_msgs/msg/ladder_array.hpp>
#include <sighthound_msgs/msg/viewpoint.hpp>
#include <sighthound_msgs/srv/ladder_viewpoints.hpp>
#include <string>
#include <vector>

#include "sighthound_orchestration/port_types.hpp"
#include "sighthound_orchestration/service_leaf.hpp"
#include "sighthound_orchestration/skill_action_node.hpp"
#include "sighthound_orchestration/view_target.hpp"

namespace sighthound_orchestration
{

/**
 * @brief The ladders' footprints from the newest /ladders, by id, map frame: centre and long side.
 *
 * Shared by the leaves of one process (sharedLadderAxes); safe to read from the tree while the
 * node's executor writes.
 */
class LadderAxes
{
public:
    /// Takes a /ladders message in, replacing what was held.
    void update(const sighthound_msgs::msg::LadderArray & ladders);

    /**
     * @brief Takes one ladder's newest fit in, as an observation's result gives it: /ladders
     *        lists that fit only after the ladder index has merged it.
     * @param[in] ladder The ladder, under its id; the other ladders are kept.
     */
    void put(const sighthound_msgs::msg::Ladder & ladder);

    /**
     * @brief A ladder's footprint as a line, its length along its yaw.
     * @param[in] id The ladder's id on /ladders, such as L3.
     * @return The footprint, or nullopt when /ladders has not listed it.
     */
    [[nodiscard]] std::optional<LadderAxis> find(const std::string & id) const;

private:
    mutable std::mutex mutex_;
    std::map<std::string, LadderAxis> axes_;  // guarded by mutex_
};

/**
 * @brief The process's LadderAxes, listening to the latched /ladders from the first call on.
 * @param[in] node The tree's node, whose executor delivers the messages.
 * @return The axes, which live until rclcpp shuts down.
 */
std::shared_ptr<LadderAxes> sharedLadderAxes(const rclcpp::Node::SharedPtr & node);

/**
 * @brief Adds one view of a ladder to its local fit (ladder_localizer's ObserveLadder), with the
 * robot standing still facing it, and hands on what the fit now says.
 *
 * Fails when no view could be taken (no such ladder, no frames, SAM 3.1 unavailable); a view that
 * found no mask of the ladder succeeds and leaves the fit as it was.
 */
class ObserveLadder : public SkillActionNode<sighthound_msgs::action::ObserveLadder>
{
public:
    ObserveLadder(const std::string & name, const BT::NodeConfig & config, RosContext context);
    static BT::PortsList providedPorts();

protected:
    bool fillGoal(Goal & goal) override;
    BT::NodeStatus judgeResult(const WrappedResult & result) override;
};

/**
 * @brief Hands on a ladder's inspection stations one per tick: on the first, it asks the ladder
 * index for them (free in the costmap with a clear view, chosen for the ladder's stance, in walking
 * order, then second choices); on each later tick, the next one; after the last, when no close
 * view of the ladder's label was among them, it asks once more and hands that view on if the
 * index now has one (the localizer may have named the model during the ring).
 *
 * A second choice (an alternate) is handed on only when the tree reported (`reached`) that the
 * station serving the same view was not reached; without reports, none is. A station the tree
 * did not finish with (`finished` false: a pause halted the step) is handed on again. FAILURE ends a
 * station loop: `outcome` then says "done" (all handed on; the views never reached are logged and
 * named in the failure text) or "error" (the index gave none: no such ladder, no costmap). The
 * next tick after "done" asks afresh.
 */
class NextStation : public ServiceLeaf
{
public:
    NextStation(const std::string & name, const BT::NodeConfig & config, RosContext context);
    static BT::PortsList providedPorts();
    BT::NodeStatus call() override;

private:
    /// Asks the ladder index for @p ladder's stations; false, with the outcome and why set, when
    /// it gives none.
    bool fetch(const std::string & ladder);
    /// Asks the ladder index once more, after the last station, for the close view of the
    /// ladder's label when none was handed on (its model may have been named during the ring);
    /// appends it when there is one.
    void fetchLabel();
    /// The ladder index's answer for @p ladder, or null when it did not answer.
    std::shared_ptr<sighthound_msgs::srv::LadderViewpoints::Response> ask(
        const std::string & ladder);
    /// Takes in what became of the station handed on last (`finished`, `reached`).
    void recordLast();
    /// Ends the loop: outcome "done", and the views never reached logged and named.
    BT::NodeStatus finish();
    /// Writes the outputs for the station at next_.
    void handOn();

    std::string ladder_;  // Whose stations are held.
    std::vector<sighthound_msgs::msg::Viewpoint> stations_;
    std::size_t next_ = 0;
    bool fetched_ = false;
    std::vector<bool> served_;   // By view: a station of it was reached (or not reported).
    bool label_handed_ = false;  // A close view of the label was handed on.
    bool label_asked_ = false;   // The index was asked again for one after the last station.
};

/**
 * @brief Saves the evidence of one view of a ladder (evidence_recorder's CaptureEvidence): every
 * camera's sharpest frame of a burst, searched for the label's code, reported on
 * /inspection/events. The robot must stand still in its posture.
 */
class CaptureEvidence : public SkillActionNode<sighthound_msgs::action::CaptureEvidence>
{
public:
    CaptureEvidence(const std::string & name, const BT::NodeConfig & config, RosContext context);
    static BT::PortsList providedPorts();

protected:
    bool fillGoal(Goal & goal) override;
    BT::NodeStatus judgeResult(const WrappedResult & result) override;
};

}  // namespace sighthound_orchestration

#endif  // SIGHTHOUND_ORCHESTRATION_SKILLS_LADDER_LEAVES_HPP
