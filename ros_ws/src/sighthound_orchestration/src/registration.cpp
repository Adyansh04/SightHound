/**
 * @file registration.cpp
 * @brief The one list binding every leaf class to the name a tree XML uses for it.
 */

#include "sighthound_orchestration/registration.hpp"

#include <behaviortree_cpp/xml_parsing.h>

#include <string>

#include "sighthound_orchestration/ros_action_node.hpp"
#include "sighthound_orchestration/skills/clear_costmaps.hpp"
#include "sighthound_orchestration/skills/ladder_leaves.hpp"
#include "sighthound_orchestration/skills/motion_leaves.hpp"
#include "sighthound_orchestration/skills/navigate_to_pose.hpp"
#include "sighthound_orchestration/skills/set_posture.hpp"
#include "sighthound_orchestration/skills/wait.hpp"
#include "sighthound_orchestration/skills/wait_for_queues.hpp"
#include "sighthound_orchestration/skills/world_model_leaves.hpp"

namespace sighthound_orchestration
{

void registerSkillNodes(BT::BehaviorTreeFactory & factory, const RosContext & context)
{
    registerLeaf<NavigateToPose>(factory, "NavigateToPose", context);
    registerLeaf<TurnTo>(factory, "TurnTo", context);
    registerLeaf<TurnBy>(factory, "TurnBy", context);
    registerLeaf<SetPosture>(factory, "SetPosture", context);
    registerLeaf<ClearCostmaps>(factory, "ClearCostmaps", context);
    registerLeaf<NextViewpoint>(factory, "NextViewpoint", context);
    registerLeaf<ReportViewpoint>(factory, "ReportViewpoint", context);
    registerLeaf<ResolveTarget>(factory, "ResolveTarget", context);
    registerLeaf<LadderApproach>(factory, "LadderApproach", context);
    registerLeaf<ObserveLadder>(factory, "ObserveLadder", context);
    registerLeaf<NextStation>(factory, "NextStation", context);
    registerLeaf<CaptureEvidence>(factory, "CaptureEvidence", context);
    registerLeaf<CleanUpWorld>(factory, "CleanUpWorld", context);
    registerLeaf<SaveWorld>(factory, "SaveWorld", context);
    registerLeaf<WaitForQueues>(factory, "WaitForQueues", context);
    registerLeaf<Wait>(factory, "Wait", context);
}

std::string nodeModelXml(const BT::BehaviorTreeFactory & factory)
{
    // Our own nodes only: Groot2 ships the built-ins.
    return BT::writeTreeNodesModelXML(factory, false);
}

}  // namespace sighthound_orchestration
