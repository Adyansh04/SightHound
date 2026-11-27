#ifndef SIGHTHOUND_ORCHESTRATION_SKILLS_WORLD_MODEL_LEAVES_HPP
#define SIGHTHOUND_ORCHESTRATION_SKILLS_WORLD_MODEL_LEAVES_HPP

/**
 * @file world_model_leaves.hpp
 * @brief BT leaves that ask the world model where to go and what is where.
 *
 * The world model only answers; these leaves and the existing NavigateToPose move the robot, so
 * the tree stays the one thing commanding the base, one goal at a time.
 */

#include <string>

#include "sighthound_orchestration/port_types.hpp"
#include "sighthound_orchestration/service_leaf.hpp"

namespace sighthound_orchestration
{

/**
 * @brief Fetches the next viewpoint: where to stand and the headings to face there.
 *
 * FAILURE ends an exploration loop: `outcome` then says whether it was "done" or an error.
 * SUCCESS with `outcome` "stuck" asks the tree to move the robot off first. While the model has
 * no map or pose yet, or SLAM is catching up, it waits, up to timeout_s.
 */
class NextViewpoint : public ServiceLeaf
{
public:
    NextViewpoint(const std::string & name, const BT::NodeConfig & config, RosContext context);
    static BT::PortsList providedPorts();
    BT::NodeStatus call() override;
};

/**
 * @brief Tells the world model whether a viewpoint was reached, so it can drop unreachable ones
 * and write off targets that stay unseen. Fails only when `viewpoint_id` is missing; a report the
 * world model does not take is logged, and the leaf still succeeds.
 */
class ReportViewpoint : public ServiceLeaf
{
public:
    ReportViewpoint(const std::string & name, const BT::NodeConfig & config, RosContext context);
    static BT::PortsList providedPorts();
    BT::NodeStatus call() override;
};

/**
 * @brief Turns a target named in words ("dustbin", "O12", "kitchen") into a reachable pose
 * facing it, for NavigateToPose.
 */
class ResolveTarget : public ServiceLeaf
{
public:
    ResolveTarget(const std::string & name, const BT::NodeConfig & config, RosContext context);
    static BT::PortsList providedPorts();
    BT::NodeStatus call() override;
};

/// Where to stand to inspect a ladder of /ladders, by its id ("L3"): the ladder index's approach
/// pose (canopy's, at a standoff that puts the ladder's top in the look-up posture's view).
class LadderApproach : public ServiceLeaf
{
public:
    LadderApproach(const std::string & name, const BT::NodeConfig & config, RosContext context);
    static BT::PortsList providedPorts();
    BT::NodeStatus call() override;
};

/// Saves the world model to disk. Succeeds only if the save did.
class SaveWorld : public ServiceLeaf
{
public:
    SaveWorld(const std::string & name, const BT::NodeConfig & config, RosContext context);
    static BT::PortsList providedPorts();
    BT::NodeStatus call() override;
};

/// Has the world model take out what it can tell is not an object, once exploring is over and
/// before the world is saved for a person to check.
class CleanUpWorld : public SaveWorld
{
public:
    using SaveWorld::SaveWorld;
    static BT::PortsList providedPorts();
};

}  // namespace sighthound_orchestration

#endif  // SIGHTHOUND_ORCHESTRATION_SKILLS_WORLD_MODEL_LEAVES_HPP
