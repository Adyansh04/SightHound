#!/usr/bin/env bash
# Runs the simulated B2 on a world and drives it through Unitree's sport API (tests/sim/scenario.py),
# then tears everything down. Results (simulator log, report.json, camera and overview frames) go to
# data/sim/runs/<world>_<time>/.
#
#   tests/sim/run.sh <world> [seconds, default 240] [scenario (default), walk, tour, nav_gate,
#   posture_gate, ladder_scan, semantic_gate, localize_gate, inspect_gate, patrol_gate,
#   ladder_dataset, agent_run or recording_kit] (the gates also start
#   the stack, sighthound_bringup, with NAV_ARGS; ladder_scan the adapter alone, on the ladders in
#   LADDERS or all standing ones;
#   semantic_gate the stack with canopy's semantic map, which needs SAM 3.1's segment_objects
#   service running, and LOOK_AROUND and EXPLORE_S for tests/sim/semantic_gate.py; localize_gate the
#   ladder index and localizer without canopy's world model, on the simulator's true odometry and
#   without Nav2 (tests/sim/localize_gate.py places the robot), with SAM 3.1 too; inspect_gate the
#   same with Nav2's costmaps for the stations (tests/sim/inspect_gate.py); patrol_gate the same
#   on the robot's own odometry, walking with Nav2 (tests/sim/patrol_gate.py); ladder_dataset the
#   ladder index and the evidence recorder on true odometry and the saved map (NAV_ARGS
#   mode:=static map:=...), no Nav2 and no SAM 3.1, for the dataset of the inspection's views of
#   every ladder (tests/sim/ladder_dataset.py; its masks after, with --masks); agent_run the same
#   stack with the mission executor for NervROS (its models from its models.toml), and
#   AGENT_SUITE (an eval suite or a GUI script), AGENT_MODEL, AGENT_PROFILE
#   and AGENT_LIMIT_S (s, default 5400) for tests/sim/agent_run.py; recording_kit the stack
#   without Nav2 and sighthound_dataset's recording kit driven by a simulated remote,
#   tests/sim/recording_kit.py)
#   (world: a file of sim/config/worlds/, e.g. site_flat, site_rough, test_open)
#   RECORD=true: the simulator's chase camera beside RViz, in <run>/video.mp4 (tests/sim/record.py).
#   TRACK=true (default): the robot's true and estimated poses, plans, commands and the controller's
#   CPU use in <run>/track.jsonl (tests/sim/track.py); draw them with tests/sim/plot_track.py.
#   GT_MASKS=true: colour frames with each ladder's true mask, in <run>/masks (sim.yaml
#   app.ground_truth_masks), for tests/sim/segment_frames.py and score_segmentation.py.
#   GATE_GOALS, GATE_REST_S, GATE_HOLD_S, GATE_FAULT, GATE_POSTURES, GATE_CLEARANCE_M, GATE_BT,
#   GATE_GOAL_POSES: to the gates (see tests/sim/nav_gate.py and posture_gate.py); GATE_DRIVER, GATE_GO_TO, GATE_PASSES,
#   GATE_INSPECT, GATE_STATIONS to tests/sim/semantic_gate.py; GATE_LADDERS, GATE_STATIONS to
#   tests/sim/patrol_gate.py.
#   KIT_ARGS, REAL_TIME_FACTOR, SIM_CAMERAS: passed to the simulator (sim/sim.py): extra Kit
#   arguments, the frames' pace against the wall clock (0.25: a quarter of real time, for a GPU
#   that cannot keep up), the cameras of the sensor profile to simulate.
#   WORLD_FROM=data/sim/runs/<run>: semantic_gate and agent_run resume canopy's world (map,
#   ladders, coverage) saved by that run instead of starting empty, localized (AMCL) on its map,
#   since canopy takes a world back only on the map it was built on.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
readonly ROOT
# The stack runs on the GPU (SAM 3.1, RViz); results are written as the calling user.
export COMPOSE_FILE="${ROOT}/compose.yaml:${ROOT}/compose.gpu.yaml"
HOST_UID=${HOST_UID:-$(id -u)}
HOST_GID=${HOST_GID:-$(id -g)}
export HOST_UID HOST_GID
readonly WORLD=${1:-site_flat}
readonly RUN_S=${2:-240}
readonly TEST=${3:-scenario}
NAME="${WORLD}_$(date +%Y%m%d_%H%M%S)"
readonly NAME
readonly OUT="data/sim/runs/${NAME}"
# The semantic costmap layer's workspace, where the image has it (Nav2 loads the plugin from it).
readonly ROS='source /opt/ros/jazzy/setup.bash && source /opt/unitree_ws/install/setup.bash && \
{ [[ ! -f /opt/semantic_ws/install/setup.bash ]] || source /opt/semantic_ws/install/setup.bash; }'
# GT_MASKS=true: the simulator saves colour frames with each ladder's true mask in <run>/masks.
GT_MASKS_DIR=$([[ ${GT_MASKS:-false} == true ]] && echo "${OUT}/masks" || true)
readonly GT_MASKS_DIR

usage() {
    echo "usage: tests/sim/run.sh <world> [seconds]" \
        "[scenario|walk|tour|nav_gate|posture_gate|ladder_scan|semantic_gate|localize_gate" \
        "|inspect_gate|patrol_gate|ladder_dataset|agent_run|recording_kit]" >&2
    exit 2
}

stop_recording() {
    # The recorder writes the video after SIGINT; wait for it, best effort. Composing an hour's
    # run side by side at full quality takes about as long as 20 min.
    docker exec sighthound-stack bash -c "pkill -INT -f '[t]ests/sim/record.py'" >/dev/null 2>&1 \
        || true
    local -r deadline=$((SECONDS + 2400))
    while docker exec sighthound-stack bash -c "pgrep -f '[t]ests/sim/record.py'" \
        >/dev/null 2>&1; do
        if ((SECONDS > deadline)); then
            echo "The recorder did not finish: see ${OUT}/record.log" >&2
            return
        fi
        sleep 2
    done
}

teardown() {
    # A teardown carries on past failures: each step is best effort.
    docker exec sighthound-sim bash -c "pkill -INT -f '[s]im/sim.py'" >/dev/null 2>&1 || true
    # Isaac Sim saves and closes on SIGINT: give it up to a minute.
    local -r stop_deadline=$((SECONDS + 60))
    while docker exec sighthound-sim bash -c "pgrep -f '[s]im/sim.py'" >/dev/null 2>&1 \
        && ((SECONDS < stop_deadline)); do
        sleep 1
    done
    docker compose --profile sim down >/dev/null 2>&1 || true
}

main() {
    [[ -f "${ROOT}/sim/config/worlds/${WORLD}.yaml" ]] || usage
    [[ ${TEST} =~ ^(scenario|walk|tour|nav_gate|posture_gate|ladder_scan|semantic_gate|localize_gate|inspect_gate|patrol_gate|ladder_dataset|agent_run|recording_kit)$ ]] \
        || usage
    cd "${ROOT}"
    mkdir -p "${OUT}"
    # The semantic map's recording view is laid out at 1920 x 1080 (the chase camera too); the
    # others at 1280 x 720.
    if [[ ${TEST} == semantic_gate || ${TEST} == agent_run ]]; then
        RECORD_SIZE=${RECORD_SIZE:-1920x1080}
    fi
    trap teardown EXIT
    docker compose --profile sim up -d stack sim
    # The simulator in the background; its log next to the results.
    docker exec -d sighthound-sim bash -c "cd /sighthound && WORLD=${WORLD} RUN_S=${RUN_S} \
        SHOWCASE=${SHOWCASE:-true} FOLLOW_CAMERA=${FOLLOW_CAMERA:-${RECORD:-false}} \
        FOLLOW_FRAMES=$([[ ${RECORD:-false} == true ]] && echo "${OUT}/follow_frames") \
        INITIAL_PHASE=${INITIAL_PHASE:-} GT_MASKS=${GT_MASKS_DIR} FOLLOW_SIZE=${RECORD_SIZE:-} \
        KIT_ARGS='${KIT_ARGS:-}' REAL_TIME_FACTOR=${REAL_TIME_FACTOR:-} SIM_CAMERAS=${SIM_CAMERAS:-} \
        /isaac-sim/python.sh sim/sim.py > ${OUT}/sim.log 2>&1"
    echo "Simulator starting (log ${OUT}/sim.log); waiting for /sportmodestate and the lidar"
    # A cold start compiles shaders for minutes. The lidar renders, so its first cloud can come a
    # minute after the physics' first state: started before it, FAST-LIO has no odometry and Nav2's
    # bring-up aborts.
    local -r deadline=$((SECONDS + 900))
    local topic
    # The cloud's stamp only: printing a whole cloud takes seconds.
    for topic in "/sportmodestate unitree_go/msg/SportModeState" \
        "/scan_cloud sensor_msgs/msg/PointCloud2 --field header.stamp --qos-reliability best_effort"; do
        until docker exec -w /sighthound sighthound-stack bash -c \
            "${ROS} && timeout 10 ros2 topic echo --once ${topic}" >/dev/null 2>&1; do
            if ((SECONDS > deadline)); then
                echo "No ${topic%% *} after 15 min: see ${OUT}/sim.log" >&2
                exit 1
            fi
            if ! docker exec sighthound-sim bash -c "pgrep -f '[s]im/sim.py'" >/dev/null 2>&1; then
                echo "The simulator exited: see ${OUT}/sim.log" >&2
                exit 1
            fi
            sleep 5
        done
    done
    if [[ ${TEST} =~ ^(semantic_gate|agent_run|localize_gate|inspect_gate|patrol_gate)$ ]]; then
        if ! docker exec -w /sighthound sighthound-stack bash -c "${ROS} && \
            timeout 60 bash -c 'until ros2 service list | grep -qx /segment_objects; do sleep 2; done'"; then
            echo "No SAM 3.1 segment_objects service: start sam3_inference first" >&2
            exit 1
        fi
        local resume_args=""
        if [[ -n ${WORLD_FROM:-} ]]; then
            cp -r "${WORLD_FROM}/world" "${OUT}/world"
            resume_args="mode:=localization map:=/sighthound/${OUT}/world/map.yaml"
        fi
        # The stack with canopy's semantic map, its world saved with the run; for the localize
        # gate the ladder index and localizer alone, the robot placed on true odometry.
        local stack_args="semantic_map:=true world_dir:=/sighthound/${OUT}/world"
        if [[ ${TEST} == localize_gate ]]; then
            stack_args="semantic_map:=true world_model:=false odometry:=ground_truth nav:=false"
        elif [[ ${TEST} == inspect_gate ]]; then
            stack_args="semantic_map:=true world_model:=false odometry:=ground_truth"
        elif [[ ${TEST} == patrol_gate ]]; then
            stack_args="semantic_map:=true world_model:=false"
        fi
        docker exec -d -w /sighthound sighthound-stack bash -c "${ROS} && \
            source ros_ws/install/setup.bash && ros2 launch sighthound_bringup bringup.launch.py \
            sim:=true ${stack_args} ${resume_args} \
            executor:=$([[ ${TEST} == agent_run ]] && echo true || echo false) ${NAV_ARGS:-} \
            > ${OUT}/stack.log 2>&1"
        RECORD_RVIZ=${RECORD_RVIZ:-/sighthound/ros_ws/install/sighthound_perception/share/sighthound_perception/rviz/semantic_map.rviz}
    elif [[ ${TEST} == ladder_dataset ]]; then
        # The ladder index (from the script's priors), the evidence recorder and the level
        # camera's lidar depth on true odometry; the stations come from the true footprints, so
        # neither Nav2 nor SAM 3.1 runs (the localizer starts but is never asked).
        docker exec -d -w /sighthound sighthound-stack bash -c "${ROS} && \
            source ros_ws/install/setup.bash && ros2 launch sighthound_bringup bringup.launch.py \
            sim:=true semantic_map:=true world_model:=false odometry:=ground_truth nav:=false \
            lidar_depth_cameras:=front_optical ${NAV_ARGS:-} > ${OUT}/stack.log 2>&1"
    elif [[ ${TEST} == recording_kit ]]; then
        # The adapter, the description and the odometry with the SLAM map, no Nav2: the remote
        # walks the robot, as Unitree's firmware does on the real one.
        docker exec -d -w /sighthound sighthound-stack bash -c "${ROS} && \
            source ros_ws/install/setup.bash && ros2 launch sighthound_bringup bringup.launch.py \
            sim:=true nav:=false ${NAV_ARGS:-} > ${OUT}/stack.log 2>&1"
    elif [[ ${TEST} == *_gate ]]; then
        # The stack under test: adapter, odometry, map -> odom and Nav2, built in ros_ws.
        docker exec -d -w /sighthound sighthound-stack bash -c "${ROS} && \
            source ros_ws/install/setup.bash && ros2 launch sighthound_bringup bringup.launch.py \
            sim:=true ${NAV_ARGS:-} > ${OUT}/stack.log 2>&1"
    elif [[ ${TEST} == ladder_scan && ${LADDER_REACH:-teleport} == navigate ]]; then
        docker exec -d -w /sighthound sighthound-stack bash -c "${ROS} && \
            source ros_ws/install/setup.bash && ros2 launch sighthound_bringup bringup.launch.py \
            sim:=true ${NAV_ARGS:-} > ${OUT}/stack.log 2>&1"
    elif [[ ${TEST} == ladder_scan ]]; then
        # The adapter alone: the scan needs postures, not the navigation stack.
        docker exec -d -w /sighthound sighthound-stack bash -c "${ROS} && \
            source ros_ws/install/setup.bash && ros2 launch sighthound_adapter adapter.launch.py \
            use_sim_time:=true > ${OUT}/stack.log 2>&1"
    fi
    if [[ ${RECORD:-false} == true ]]; then
        docker exec -d -w /sighthound sighthound-stack bash -c "${ROS} && \
            source ros_ws/install/setup.bash && RECORD_RVIZ=${RECORD_RVIZ:-} \
            RECORD_SIZE=${RECORD_SIZE:-1280x720} \
            python3 -u tests/sim/record.py ${OUT} > ${OUT}/record.log 2>&1"
    fi
    if [[ ${TRACK:-true} == true ]]; then
        docker exec -d -w /sighthound sighthound-stack bash -c "${ROS} && \
            source ros_ws/install/setup.bash && \
            python3 -u tests/sim/track.py ${OUT} > ${OUT}/track.log 2>&1"
    fi
    # A failed test still stops the recording, so its video is kept.
    local status=0
    docker exec -w /sighthound sighthound-stack bash -c "${ROS} && \
        { [[ -f ros_ws/install/setup.bash ]] && source ros_ws/install/setup.bash; true; } && \
        GATE_HOLD_S=${GATE_HOLD_S:-0} GATE_REST_S=${GATE_REST_S:-60} \
        GATE_CLEARANCE_M=${GATE_CLEARANCE_M:-1.0} GATE_BT=${GATE_BT:-} GATE_GOAL_POSES='${GATE_GOAL_POSES:-}' \
        GATE_FAULT=${GATE_FAULT:-controller} GATE_POSTURES=${GATE_POSTURES:-true} WORLD=${WORLD} \
        LADDER_REACH=${LADDER_REACH:-teleport} GATE_INITIAL_POSE=${GATE_INITIAL_POSE:-} \
        LOOK_AROUND=${LOOK_AROUND:-up,down} EXPLORE_S=${EXPLORE_S:-1500} \
        AGENT_MODEL=${AGENT_MODEL:-} AGENT_PROFILE=${AGENT_PROFILE:-} \
        AGENT_LIMIT_S=${AGENT_LIMIT_S:-5400} \
        BAG_LADDERS=${BAG_LADDERS:-} KIT_PROFILE=${KIT_PROFILE:-sensors} \
        GATE_DRIVER=${GATE_DRIVER:-script} GATE_GO_TO=${GATE_GO_TO:-false} \
        GATE_PASSES=${GATE_PASSES:-frontier,coverage} GATE_INSPECT=${GATE_INSPECT:-false} \
        GATE_STATIONS=${GATE_STATIONS:-3} GATE_LADDERS=${GATE_LADDERS:-} \
        python3 -u tests/sim/${TEST}.py ${OUT} ${GATE_GOALS:-} ${LADDERS:-} ${AGENT_SUITE:-}" \
        || status=$?
    if [[ ${RECORD:-false} == true ]]; then
        stop_recording
    fi
    echo "Results in ${OUT}"
    return "${status}"
}

main "$@"
