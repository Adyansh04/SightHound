#!/usr/bin/env bash
# Runs the stack container on the robot's computer (an arm64 Jetson, offline), from the checkout
# robot_sync.sh copied there. Plain `docker run`, no compose and no GPU: the stack's own nodes
# need neither.
#
#   scripts/robot_stack.sh setup    # load the image (when its tar is newer), start, build ros_ws
#   scripts/robot_stack.sh start    # start the container (detached), the checkout at /sighthound
#   scripts/robot_stack.sh build    # colcon build in the container, capped for the Orin's memory
#   scripts/robot_stack.sh shell    # a shell in it, ROS and the workspace sourced
#   scripts/robot_stack.sh stop
#
# Environment: ROBOT_ENV (default .env.robot) gives ROS_DOMAIN_ID, CYCLONEDDS_PROFILE, ROBOT_NIC.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
readonly ROOT
readonly NAME=sighthound-stack
readonly IMAGE=sighthound-stack:arm64
readonly IMAGE_TAR="${ROOT}/data/robot/sighthound-stack-arm64.tar.gz"
readonly STAMP="${ROOT}/data/robot/.loaded"
readonly ROS="source /opt/ros/jazzy/setup.bash && source /opt/unitree_ws/install/setup.bash \
&& source /opt/semantic_ws/install/setup.bash"

usage() {
    sed -n '2,13p' "${BASH_SOURCE[0]}" >&2
    exit 2
}

load_image() {
    if [[ -f ${IMAGE_TAR} && (! -f ${STAMP} || ${IMAGE_TAR} -nt ${STAMP}) ]]; then
        echo "loading ${IMAGE_TAR}"
        gunzip -c "${IMAGE_TAR}" | docker load
        touch "${STAMP}"
    fi
    docker image inspect "${IMAGE}" > /dev/null || {
        echo "no ${IMAGE}: run scripts/robot_sync.sh on the laptop first" >&2
        exit 1
    }
}

start() {
    if docker ps --format '{{.Names}}' | grep -qx "${NAME}"; then
        return
    fi
    docker rm -f "${NAME}" > /dev/null 2>&1 || true  # a stopped one from before
    local -r env_file="${ROOT}/${ROBOT_ENV:-.env.robot}"
    # shellcheck disable=SC1090  # the env file is the repo's own
    set -a && source "${env_file}" && set +a
    docker run -d --name "${NAME}" --init --network host --ipc host \
        -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
        -e CYCLONEDDS_URI="file:///sighthound/config/${CYCLONEDDS_PROFILE:-cyclonedds_robot.xml}" \
        -e ROBOT_NIC="${ROBOT_NIC:-}" -e USE_SIM_TIME=false \
        -v "${ROOT}:/sighthound" -w /sighthound "${IMAGE}" sleep infinity > /dev/null
    echo "started ${NAME}"
}

build() {
    # The Orin shares 64 GB between CPU and GPU: four packages at a time, six jobs each.
    docker exec -w /sighthound/ros_ws "${NAME}" bash -c "${ROS} && MAKEFLAGS=-j6 \
        colcon build --parallel-workers 4 --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo \
        -DBUILD_TESTING=OFF --event-handlers console_direct- 2>&1 \
        | grep -E ' error|error:|Summary|Failed|Finished'"
}

main() {
    [[ $# -eq 1 ]] || usage
    case $1 in
        setup) load_image && start && build ;;
        start) load_image && start ;;
        build) build ;;
        shell)
            docker exec -it -w /sighthound "${NAME}" bash -c \
                "${ROS} && source ros_ws/install/setup.bash; exec bash"
            ;;
        stop) docker rm -f "${NAME}" ;;
        *) usage ;;
    esac
}

main "$@"
