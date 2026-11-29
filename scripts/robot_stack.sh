#!/usr/bin/env bash
# Runs the stack container on the robot's Orin (arm64, JetPack 6), from the checkout robot_sync.sh
# copied there, with the robot's own sensors: the D455 on USB, the lidar and Unitree's camera
# multicast on the robot's network. Plain `docker run`, no compose; on a Jetson the GPU with
# JetPack's own CUDA and TensorRT, for SAM 3.1's engines.
#
#   scripts/robot_stack.sh setup    # load the image (when its tar is newer), start, build ros_ws
#   scripts/robot_stack.sh start    # start the container (detached), the checkout at /sighthound
#   scripts/robot_stack.sh build    # colcon build in the container, capped for the Orin's memory
#   scripts/robot_stack.sh launch [args]  # robot.launch.py in it: the drivers and the stack
#   scripts/robot_stack.sh shell    # a shell in it, ROS and the workspace sourced
#   scripts/robot_stack.sh stop
#
# Environment: ROBOT_ENV (default .env.orin) gives ROS_DOMAIN_ID, CYCLONEDDS_PROFILE, ROBOT_NIC.
# Docker runs through sudo when this user may not use it directly.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
readonly ROOT
readonly NAME=sighthound-stack
readonly IMAGE=sighthound-stack:arm64
readonly IMAGE_TAR="${ROOT}/data/robot/sighthound-stack-arm64.tar.gz"
# JetPack's TensorRT, copied into the checkout (data/ is the robot's own, robot_sync.sh leaves it):
# the container gets its libraries and headers without the rest of the host's.
readonly TENSORRT=data/jetson/tensorrt
readonly STAMP="${ROOT}/data/robot/.loaded"
readonly ROS="source /opt/ros/jazzy/setup.bash && source /opt/unitree_ws/install/setup.bash \
&& source /opt/semantic_ws/install/setup.bash && source /opt/rslidar_ws/install/setup.bash"
# The vendor's drivers and motion FSM hold the camera, the lidar's ports and the sport API.
readonly THEIRS='rslidar_sdk_node|realsense2_camera_node|xsens_mti_node|FSM_b2\.py|mononavi'
DOCKER=(docker)

usage() {
    # The header comment, up to the first line of code.
    sed -n '2,/^set /{/^#/p}' "${BASH_SOURCE[0]}" >&2
    exit "${1:-2}"
}

load_image() {
    if [[ -f ${IMAGE_TAR} && (! -f ${STAMP} || ${IMAGE_TAR} -nt ${STAMP}) ]]; then
        echo "loading ${IMAGE_TAR}"
        gunzip -c "${IMAGE_TAR}" | "${DOCKER[@]}" load
        touch "${STAMP}"
    fi
    "${DOCKER[@]}" image inspect "${IMAGE}" > /dev/null || {
        echo "no ${IMAGE}: run scripts/robot_sync.sh --fetch-image first" >&2
        exit 1
    }
}

# Copies JetPack's TensorRT libraries and headers into TENSORRT, again after a JetPack update.
stage_tensorrt() {
    local -r dest="${ROOT}/${TENSORRT}"
    local version
    version=$(md5sum < /usr/include/aarch64-linux-gnu/NvInferVersion.h)
    if [[ -f ${dest}/version && $(< "${dest}/version") == "${version}" ]]; then
        return
    fi
    mkdir -p "${dest}/lib" "${dest}/include"
    cp -a /usr/lib/aarch64-linux-gnu/libnvinfer*.so* /usr/lib/aarch64-linux-gnu/libnvonnxparser*.so* \
        "${dest}/lib/"
    cp -a /usr/include/aarch64-linux-gnu/NvInfer*.h /usr/include/aarch64-linux-gnu/NvOnnx*.h \
        "${dest}/include/"
    echo "${version}" > "${dest}/version"
}

start() {
    if "${DOCKER[@]}" ps --format '{{.Names}}' | grep -qx "${NAME}"; then
        return
    fi
    if pgrep -af "${THEIRS}" >&2; then
        echo "the vendor's drivers or FSM run (above): stop them before starting ours" >&2
        exit 1
    fi
    "${DOCKER[@]}" rm -f "${NAME}" > /dev/null 2>&1 || true  # a stopped one from before
    local env_file=${ROBOT_ENV:-.env.orin}
    [[ ${env_file} == /* ]] || env_file="${ROOT}/${env_file}"
    # shellcheck disable=SC1090  # the env file is the repo's own
    set -a && source "${env_file}" && set +a
    local gpu=()
    if [[ -f /etc/nv_tegra_release ]]; then
        stage_tensorrt
        # NVIDIA's runtime mounts the GPU's devices and driver (nvidia/); CUDA is JetPack's own.
        # The driver opens /dev/dri's render nodes: without their group CUDA answers "operation
        # not supported".
        gpu=(--runtime nvidia -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all
            -v "$(readlink -f /usr/local/cuda):/usr/local/cuda:ro" -e CUDAToolkit_ROOT=/usr/local/cuda
            -e CMAKE_LIBRARY_PATH="/sighthound/${TENSORRT}/lib"
            -e CPLUS_INCLUDE_PATH="/sighthound/${TENSORRT}/include"
            -e LD_LIBRARY_PATH="/usr/local/cuda/lib64:/sighthound/${TENSORRT}/lib:/usr/lib/aarch64-linux-gnu/nvidia")
        local render_gid
        render_gid=$(getent group render | cut -d: -f3 || true)
        if [[ -n ${render_gid} ]]; then
            gpu+=(--group-add "${render_gid}")
        fi
    fi
    # Privileged with /dev and udev: realsense2_camera opens the D455 over USB and finds it again
    # after it resets.
    "${DOCKER[@]}" run -d --name "${NAME}" --init --network host --ipc host --privileged \
        -v /dev:/dev -v /run/udev:/run/udev:ro "${gpu[@]}" \
        -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
        -e CYCLONEDDS_URI="file:///sighthound/config/${CYCLONEDDS_PROFILE:-cyclonedds_robot.xml}" \
        -e ROBOT_NIC="${ROBOT_NIC:-}" -e USE_SIM_TIME=false \
        -v "${ROOT}:/sighthound" -w /sighthound "${IMAGE}" sleep infinity > /dev/null
    echo "started ${NAME}"
}

build() {
    # The Orin shares 64 GB between CPU and GPU: four packages at a time, six jobs each.
    # pipefail: a failed build stops here, not at the last stage of the pipe (grep).
    "${DOCKER[@]}" exec -w /sighthound/ros_ws "${NAME}" bash -c "set -o pipefail; ${ROS} \
        && MAKEFLAGS=-j6 \
        colcon build --parallel-workers 4 --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo \
        -DBUILD_TESTING=OFF --event-handlers console_direct- 2>&1 \
        | grep -E ' error|error:|Summary|Failed|Finished'"
}

main() {
    [[ $# -ge 1 ]] || usage
    docker info > /dev/null 2>&1 || DOCKER=(sudo docker)
    local -r command=$1
    shift
    case ${command} in
        setup) load_image && start && build ;;
        start) load_image && start ;;
        build) build ;;
        launch)
            "${DOCKER[@]}" exec -it -w /sighthound "${NAME}" bash -c \
                "${ROS} && source ros_ws/install/setup.bash \
                && exec ros2 launch sighthound_bringup robot.launch.py \"\$@\"" _ "$@"
            ;;
        shell)
            "${DOCKER[@]}" exec -it -w /sighthound "${NAME}" bash -c \
                "${ROS} && source ros_ws/install/setup.bash; exec bash"
            ;;
        stop) "${DOCKER[@]}" rm -f "${NAME}" ;;
        -h | --help) usage 0 ;;
        *) usage ;;
    esac
}

main "$@"
