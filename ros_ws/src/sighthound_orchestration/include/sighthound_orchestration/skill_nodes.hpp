#ifndef SIGHTHOUND_ORCHESTRATION_SKILL_NODES_HPP
#define SIGHTHOUND_ORCHESTRATION_SKILL_NODES_HPP

/**
 * @file skill_nodes.hpp
 * @brief Umbrella over the skill leaves and their registration.
 *
 * Leaves are thin clients: Nav2, canopy and the robot adapter plan and move, and the tree
 * sequences them. Nothing here commands motion except through those.
 */

#include "sighthound_orchestration/port_types.hpp"
#include "sighthound_orchestration/registration.hpp"
#include "sighthound_orchestration/skills/clear_costmaps.hpp"
#include "sighthound_orchestration/skills/motion_leaves.hpp"
#include "sighthound_orchestration/skills/navigate_to_pose.hpp"
#include "sighthound_orchestration/skills/set_posture.hpp"
#include "sighthound_orchestration/skills/wait.hpp"
#include "sighthound_orchestration/skills/wait_for_queues.hpp"
#include "sighthound_orchestration/skills/world_model_leaves.hpp"

#endif  // SIGHTHOUND_ORCHESTRATION_SKILL_NODES_HPP
