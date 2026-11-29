#!/usr/bin/env bash
# The simulator regression suite, for the end of each simulator session: the Nav2 benchmarks on
# site_flat's saved map (the 6 seeded goals, the stations' tree, short moves round the robot), the
# patrol gate on site_edges and site_flat, the posture gate, and the labelled review set replayed
# from its call logs (no network) and scored (a false safe fails it). One simulator at a time:
# each step tears the last one down. Each gate's run lands in data/sim/runs/; one line per step in
# data/sim/regression-<time>.txt.
#
#   tests/sim/regression.sh [--print] [nav] [patrol] [posture] [review]   (default: all four)
#
# --print shows the commands instead of running them. The patrol gate needs SAM 3.1's
# segment_objects service (sam3_inference) running. MAP: the saved site_flat map the benchmarks and
# the patrol localise on (a run's world/map.yaml, from tests/sim/run.sh site_flat <s> nav_gate with
# NAV_ARGS mode:=mapping); REVIEW_SET: the labelled dataset run the review replays (a run's
# ladder_dataset folder with its review call logs). Both are required by the steps that use them.
# Exits 1 when any step fails.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
readonly ROOT
export COMPOSE_FILE="${ROOT}/compose.yaml:${ROOT}/compose.gpu.yaml"
MAP=${MAP:-}
REVIEW_SET=${REVIEW_SET:-}
readonly PROFILE=ros_ws/src/sighthound_bringup/config/nervros/nervros.toml
readonly CHECKLIST=ros_ws/src/sighthound_bringup/config/nervros/review/checklist.toml
readonly SHORT_MOVES='3.0,0.0,0.0;2.4,0.0,0.0;2.4,-0.8,0.0;3.2,-0.8,0.0;1.0,-0.8,3.14'
SUMMARY="${ROOT}/data/sim/regression-$(date +%Y%m%d_%H%M%S).txt"
print=false
failures=0
steps=()

usage() {
    echo "usage: tests/sim/regression.sh [--print] [nav] [patrol] [posture] [review]" >&2
    exit 2
}

# One step: its command under a timeout, its exit status in the summary, the simulator down after.
step() {
    local name=$1 limit_s=$2
    shift 2
    if [[ ${print} == true ]]; then
        echo "${name}: $*"
        return 0
    fi
    local status=0
    timeout "${limit_s}" "$@" || status=$?
    # Nothing to stop is fine: the review step starts no simulator.
    docker compose --profile sim down > /dev/null 2>&1 || true
    echo "${name} exit=${status}" | tee -a "${SUMMARY}"
    ((status == 0)) || failures=$((failures + 1))
}

# A step's input path: required unless the commands are only printed.
require() {
    local -n path=$1
    if [[ -z ${path} ]]; then
        if [[ ${print} == true ]]; then
            path="<$1>"
        else
            echo "$1 is not set: see the header of tests/sim/regression.sh" >&2
            exit 2
        fi
    fi
}

nav() {
    require MAP
    local args="mode:=static map:=/sighthound/${MAP}"
    local common=(env "NAV_ARGS=${args}" GATE_REST_S=0 GATE_CLEARANCE_M=1.0 SHOWCASE=false)
    step nav_goals 2100 "${common[@]}" tests/sim/run.sh site_flat 900 nav_gate
    step nav_stations 2100 "${common[@]}" \
        GATE_BT=package://sighthound_navigation/config/navigate_to_position.xml \
        tests/sim/run.sh site_flat 900 nav_gate
    step nav_short 2100 "${common[@]}" "GATE_GOAL_POSES=${SHORT_MOVES}" \
        tests/sim/run.sh site_flat 900 nav_gate
}

patrol() {
    require MAP
    step patrol_edges 7200 env NAV_ARGS=mode:=mapping SHOWCASE=false \
        tests/sim/run.sh site_edges 6000 patrol_gate
    step patrol_flat 7200 env "NAV_ARGS=mode:=localization map:=/sighthound/${MAP}" \
        SHOWCASE=false tests/sim/run.sh site_flat 6000 patrol_gate
}

posture() {
    step posture 1800 env SHOWCASE=false tests/sim/run.sh site_flat 420 posture_gate
}

review() {
    require REVIEW_SET
    # The replay answers every call from the set's logs into <set>/replays/<time>/.
    local cli="cd ros_ws/src/nervros && CARGO_HOME=/sighthound/data/cache/nervros/cargo \
CARGO_TARGET_DIR=/sighthound/data/cache/nervros/target cargo run --locked --quiet \
-p nervros-cli --no-default-features -- --profile /sighthound/${PROFILE} \
review /sighthound/${REVIEW_SET} --replay"
    step review_replay 3600 docker compose run --rm --no-deps stack bash -c "${cli}"
    [[ ${print} == true ]] && return 0
    local replay
    replay=$(ls -1d "${ROOT}/${REVIEW_SET}"/replays/*/ 2> /dev/null | sort | tail -1)
    if [[ -z ${replay} ]]; then
        echo "review_score exit=1 (no replay written)" | tee -a "${SUMMARY}"
        failures=$((failures + 1))
        return 0
    fi
    # The scorer reads the truth beside the verdicts; a replay folder holds only the review.
    cp --update=none "${ROOT}/${REVIEW_SET}/ladders.json" "${ROOT}/${REVIEW_SET}/index_ids.json" \
        "${replay}"
    step review_score 120 python3 tests/eval/score.py "${replay}" "${CHECKLIST}"
}

main() {
    for arg in "$@"; do
        case ${arg} in
            --print) print=true ;;
            nav | patrol | posture | review) steps+=("${arg}") ;;
            -h | --help) usage ;;
            *) usage ;;
        esac
    done
    [[ ${#steps[@]} -gt 0 ]] || steps=(nav patrol posture review)
    cd "${ROOT}"
    [[ ${print} == true ]] || mkdir -p "$(dirname "${SUMMARY}")"
    for s in "${steps[@]}"; do
        "${s}"
    done
    [[ ${print} == true ]] || echo "summary: ${SUMMARY}"
    ((failures == 0))
}

main "$@"
