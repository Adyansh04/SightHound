#ifndef SIGHTHOUND_ORCHESTRATION_SKILLS_CLEAR_COSTMAPS_HPP
#define SIGHTHOUND_ORCHESTRATION_SKILLS_CLEAR_COSTMAPS_HPP

/**
 * @file clear_costmaps.hpp
 * @brief BT leaf that wipes both Nav2 costmaps.
 */

#include <string>

#include "sighthound_orchestration/service_leaf.hpp"

namespace sighthound_orchestration
{

/**
 * @brief Wipes both Nav2 costmaps.
 *
 * Run before a walk so a stale obstacle (something that has since moved) does not block a free
 * path. Succeeds even if a clear fails: Nav2 plans on a stale costmap.
 */
class ClearCostmaps : public ServiceLeaf
{
public:
    ClearCostmaps(const std::string & name, const BT::NodeConfig & config, RosContext context);
    static BT::PortsList providedPorts();
    BT::NodeStatus call() override;
};

}  // namespace sighthound_orchestration

#endif  // SIGHTHOUND_ORCHESTRATION_SKILLS_CLEAR_COSTMAPS_HPP
