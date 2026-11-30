#!/usr/bin/env bash
# Copies what the robot's computer needs to run the stack offline, from the laptop: the source
# (no build outputs, recordings or caches), the ladder models, the OCR models, SAM 3.1's ONNX
# graphs and, when it is newer than the robot's copy, the arm64 stack image
# (data/robot/sighthound-stack-arm64.tar.gz, from `scripts/robot_sync.sh --save-image`). The robot
# needs no internet. The source copy deletes what the checkout lacks in dest, so dest must be a
# folder of its own whose name contains "sighthound".
#
#   scripts/robot_sync.sh <user@robot> [dest, default sighthound, relative to the robot's home]
#   scripts/robot_sync.sh --save-image        # write the image tar from sighthound-stack:arm64
#   scripts/robot_sync.sh --fetch-image       # or download it (laptop or robot): the arm64 build
#                                             # of the release at IMAGE_URL (default below)
#   scripts/robot_sync.sh --pull-runs <user@robot> [dest]
#       # every 5 s, the robot's data/runs into the laptop's: NervROS reviews the evidence the
#       # robot records (it takes the newest run folder as the live one); Ctrl-C ends it
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
readonly ROOT
readonly IMAGE_TAR="data/robot/sighthound-stack-arm64.tar.gz"
readonly IMAGE_URL=${IMAGE_URL:-https://github.com/Adyansh04/sighthound-images/releases/download/stack-arm64}

usage() {
    echo "usage: $0 <user@robot> [dest] | $0 --save-image | $0 --fetch-image |" \
        "$0 --pull-runs <user@robot> [dest]" >&2
    exit "${1:-2}"
}

# Refuses a destination that rsync --delete could empty of more than the checkout: a home or
# root folder, a parent, or one not named for the project.
check_dest() {
    local -r dest=$1
    case ${dest} in
        '' | . | .. | '~' | / | */.. | ../* | */../*)
            echo "refusing dest '${dest}': it must be a folder of its own" >&2
            exit 2
            ;;
    esac
    if [[ ${dest##*/} != *sighthound* ]]; then
        echo "refusing dest '${dest}': its name must contain 'sighthound'" >&2
        exit 2
    fi
}

save_image() {
    mkdir -p "${ROOT}/data/robot"
    # gzip, not zstd: every Jetson image has gunzip.
    docker save sighthound-stack:arm64 | gzip -1 > "${ROOT}/${IMAGE_TAR}.partial"
    mv "${ROOT}/${IMAGE_TAR}.partial" "${ROOT}/${IMAGE_TAR}"
    ls -lh "${ROOT}/${IMAGE_TAR}"
}

fetch_image() {
    # The release is public, so curl does it on the laptop and on the robot alike.
    local -r url=${IMAGE_URL}
    local -r parts="${ROOT}/data/robot/parts"
    rm -rf "${parts:?}" && mkdir -p "${parts}"
    curl -fsSL --retry 3 -o "${parts}/SHA256SUMS" "${url}/SHA256SUMS"
    local name
    while read -r _ name; do
        curl -fL --retry 3 -o "${parts}/${name}" "${url}/${name}"
    done < "${parts}/SHA256SUMS"
    (cd "${parts}" && sha256sum -c SHA256SUMS)
    cat "${parts}"/sighthound-stack-arm64.tar.gz.part* > "${ROOT}/${IMAGE_TAR}.partial"
    mv "${ROOT}/${IMAGE_TAR}.partial" "${ROOT}/${IMAGE_TAR}"
    rm -rf "${parts}"
    ls -lh "${ROOT}/${IMAGE_TAR}"
}

pull_runs() {
    local -r robot=$1
    local -r dest=$2
    mkdir -p "${ROOT}/data/runs"
    while true; do
        # A failed pull (the link dropped) is retried on the next round.
        rsync -a --partial "${robot}:${dest}/data/runs/" "${ROOT}/data/runs/" || true
        sleep 5
    done
}

main() {
    [[ $# -ge 1 ]] || usage
    if [[ $1 == --save-image ]]; then
        save_image
        return
    fi
    if [[ $1 == --fetch-image ]]; then
        fetch_image
        return
    fi
    if [[ $1 == --pull-runs ]]; then
        [[ $# -ge 2 ]] || usage
        pull_runs "$2" "${3:-sighthound}"
        return
    fi
    if [[ $1 == -h || $1 == --help ]]; then
        usage 0
    fi
    local -r robot=$1
    local -r dest=${2:-sighthound}
    check_dest "${dest}"
    # The source: what the stack builds and runs from, nothing the robot makes itself.
    rsync -a --info=progress2 --delete \
        --exclude '/ros_ws/build/' --exclude '/ros_ws/install/' --exclude '/ros_ws/log/' \
        --exclude '/ros_ws/build_*/' --exclude '/ros_ws/install_*/' \
        --exclude '/ros_ws/src/nervros/target/' \
        --exclude '/data/' --exclude '/.git/' --exclude '/.vscode/' --exclude '*.mp4' \
        "${ROOT}/" "${robot}:${dest}/"
    # Data the stack reads: the ladder library (the localizer's shape match) and the OCR models.
    local path
    # SAM 3.1's ONNX graphs too; its engines are built on the robot's own GPU at the first start.
    for path in data/assets/ladders/models data/models/rapidocr data/models/sam3; do
        if [[ -d "${ROOT}/${path}" ]]; then
            ssh "${robot}" "mkdir -p '${dest}/${path}'"
            rsync -a --delete --exclude 'engines/' "${ROOT}/${path}/" "${robot}:${dest}/${path}/"
        else
            echo "skipped ${path}: not on this laptop" >&2
        fi
    done
    if [[ -f "${ROOT}/${IMAGE_TAR}" ]]; then
        ssh "${robot}" "mkdir -p '${dest}/data/robot'"
        rsync -a --info=progress2 "${ROOT}/${IMAGE_TAR}" "${robot}:${dest}/${IMAGE_TAR}"
    else
        echo "no ${IMAGE_TAR}: run $0 --save-image after building sighthound-stack:arm64" >&2
    fi
    echo "synced to ${robot}:${dest}; there: scripts/robot_stack.sh setup"
}

main "$@"
