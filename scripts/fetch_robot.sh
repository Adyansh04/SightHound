#!/usr/bin/env bash
# Fetches the B2's model and its walking policy into data/robot/ (not committed):
#   data/robot/b2_description/{urdf,meshes}   robot_lab's B2 description (from unitree_ros, BSD-3)
#   data/robot/policy/{policy.pt,config.yaml,base.yaml}   rl_sar's B2 policy, trained with
#                                                          robot_lab (Apache-2.0)
# Then convert the policy once with scripts/policy_to_onnx.py. Both at fixed commits.
#
#   scripts/fetch_robot.sh
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
readonly ROOT
readonly DEST="${ROOT}/data/robot"
readonly ROBOT_LAB=https://raw.githubusercontent.com/fan-ziqi/robot_lab/26acb225aad129e222da7a34ba11f39e29b73e39/source/robot_lab/robot_lab/assets/data/Robots/unitree/b2_description
readonly RL_SAR=https://raw.githubusercontent.com/fan-ziqi/rl_sar/376d42c9b128f963ab08579762d5a216a976ce39/policy/b2
readonly MESHES=(base_link FL_hip FL_thigh FL_calf FR_hip FR_thigh FR_calf RL_hip RL_thigh RL_calf
    RR_hip RR_thigh RR_calf)

fetch() {
    curl -fsSL --retry 3 --max-time 120 -o "$2" "$1"
}

main() {
    mkdir -p "${DEST}/b2_description/urdf" "${DEST}/b2_description/meshes" "${DEST}/policy" \
        "${ROOT}/ros_ws/src/sighthound_description/meshes"
    fetch "${ROBOT_LAB}/urdf/b2_description.urdf" "${DEST}/b2_description/urdf/b2_description.urdf"
    local mesh
    for mesh in "${MESHES[@]}"; do
        fetch "${ROBOT_LAB}/meshes/${mesh}.dae" "${DEST}/b2_description/meshes/${mesh}.dae"
        # sighthound_description's URDF points at its own meshes/.
        cp "${DEST}/b2_description/meshes/${mesh}.dae" \
            "${ROOT}/ros_ws/src/sighthound_description/meshes/${mesh}.dae"
    done
    fetch "${RL_SAR}/robot_lab/policy.pt" "${DEST}/policy/policy.pt"
    fetch "${RL_SAR}/robot_lab/config.yaml" "${DEST}/policy/config.yaml"
    fetch "${RL_SAR}/base.yaml" "${DEST}/policy/base.yaml"
    echo "Fetched into ${DEST}"
}

main "$@"
