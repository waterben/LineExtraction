#!/bin/bash
# =============================================================================
# setup_mdb_dataset.sh - Download and prepare Middlebury Stereo Dataset
# =============================================================================
#
# This script downloads the Middlebury Stereo Evaluation v3 images and
# prepares it for use with the LineExtraction performance tests and stereo
# reconstruction demos.
#
# For each scene, the script extracts:
#   - im0.png  (left image)
#   - im1.png  (right image)
#   - calib.txt (calibration: cam0, cam1, doffs, baseline, width, height, ndisp)
# and, for the 15 training scenes, the ground truth disparity:
#   - disp0GT.pfm (disparity of the left image; unknown values are infinite)
#
# Layout: resources/datasets/MDB/MiddEval3-{Q|H|F}/{scene}/im0.png
#                                                          /im1.png
#                                                          /calib.txt
#                                                          /disp0GT.pfm
#
# Source: https://vision.middlebury.edu/stereo/submit3/ (30 scenes)
#
# License: No license stated by the authors; cite the Middlebury papers.
#   The data is not part of LineExtraction, is not covered by its MIT
#   license and is never committed. Check the current terms at
#   https://vision.middlebury.edu/stereo/data/ before using it, and in particular
#   before publishing results or using it commercially.
#
# Usage:
#   ./tools/scripts/setup_mdb_dataset.sh [--resolution Q|H|F|all]
#
# Options:
#   --resolution Q     Quarter resolution only (~45 MB)
#   --resolution H     Half resolution only (~165 MB)
#   --resolution F     Full resolution only (~560 MB)
#   --resolution all   All resolutions (default, ~770 MB)
#   --clean            Remove existing MDB data before download
#   --help             Show this help message
#
# =============================================================================

set -euo pipefail

echo "NOTE: this dataset is third-party data, not covered by LineExtraction's"
echo "      MIT license. Terms: No license stated by the authors; cite the Middlebury papers."
echo "      Check https://vision.middlebury.edu/stereo/data/ before use."

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
MDB_DIR="${WORKSPACE_ROOT}/resources/datasets/MDB"
MDB_BASE_URL="https://vision.middlebury.edu/stereo/submit3/zip"

# Resolutions to download
RESOLUTIONS="all"
CLEAN=false

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
NC='\033[0m' # No Color

log_info() {
    echo -e "${GREEN}[INFO]${NC} $1"
}

log_error() {
    echo -e "${RED}[ERROR]${NC} $1"
}

show_help() {
    sed -n '5,/^# ====/{/^# ====/!p}' "$0"
    exit 0
}

# Parse arguments
while [[ $# -gt 0 ]]; do
    case $1 in
        --resolution)
            RESOLUTIONS="$2"
            shift 2
            ;;
        --clean)
            CLEAN=true
            shift
            ;;
        --help|-h)
            show_help
            ;;
        *)
            log_error "Unknown option: $1"
            show_help
            ;;
    esac
done

# Validate resolution
case $RESOLUTIONS in
    Q|H|F|all)
        ;;
    *)
        log_error "Invalid resolution: $RESOLUTIONS (must be Q, H, F, or all)"
        exit 1
        ;;
esac

# Clean if requested
if [[ "$CLEAN" == true ]]; then
    log_info "Cleaning existing MDB data..."
    rm -rf "${MDB_DIR}"
fi

# Temporary directory for downloads
TMP_DIR=$(mktemp -d)
# shellcheck disable=SC2064 # TMP_DIR is fixed, so expanding it now is intended
trap "rm -rf ${TMP_DIR}" EXIT

# Download one resolution, a single archive of all scenes:
#   MiddEval3/{training|test}{Q|H|F}/{scene}/{im0.png,im1.png,calib.txt}
download_resolution() {
    local res=$1
    local output_dir="${MDB_DIR}/MiddEval3-${res}"
    local url="${MDB_BASE_URL}/MiddEval3-data-${res}.zip"
    local zip_file="${TMP_DIR}/MiddEval3-data-${res}.zip"
    local extract_dir="${TMP_DIR}/${res}"

    # Only a complete download leaves the marker
    if [[ -f "${output_dir}/.complete" ]]; then
        log_info "  [SKIP] images already exist (--clean downloads them again)"
        return 0
    fi

    if ! curl -fL --retry 3 --progress-bar -o "$zip_file" "$url"; then
        log_error "  Could not download ${url}"
        return 1
    fi
    if ! unzip -q -o "$zip_file" '*/im0.png' '*/im1.png' '*/calib.txt' -d "$extract_dir"; then
        log_error "  Invalid archive ${url}"
        return 1
    fi
    rm -f "$zip_file"

    # `set -e` does not apply in here, because the caller tests the result
    mkdir -p "$output_dir" || return 1
    local scene_dir
    for scene_dir in "${extract_dir}"/MiddEval3/{training,test}"${res}"/*/; do
        if ! cp -r "$scene_dir" "$output_dir/"; then
            log_error "  Could not copy $(basename "$scene_dir") to ${output_dir}"
            return 1
        fi
        ((++scenes))
    done
    rm -rf "$extract_dir"
    touch "${output_dir}/.complete"
}

# The ground truth of the training scenes is an archive of its own:
#   MiddEval3/training{Q|H|F}/{scene}/disp0GT.pfm
download_ground_truth() {
    local res=$1
    local output_dir="${MDB_DIR}/MiddEval3-${res}"
    local url="${MDB_BASE_URL}/MiddEval3-GT0-${res}.zip"
    local zip_file="${TMP_DIR}/MiddEval3-GT0-${res}.zip"
    local extract_dir="${TMP_DIR}/${res}-truth"

    if [[ -f "${output_dir}/.complete-truth" ]]; then
        log_info "  [SKIP] ground truth already exists"
        return 0
    fi

    if ! curl -fL --retry 3 --progress-bar -o "$zip_file" "$url"; then
        log_error "  Could not download ${url}"
        return 1
    fi
    if ! unzip -q -o "$zip_file" '*/disp0GT.pfm' -d "$extract_dir"; then
        log_error "  Invalid archive ${url}"
        return 1
    fi
    rm -f "$zip_file"

    local scene_dir scene
    for scene_dir in "${extract_dir}"/MiddEval3/training"${res}"/*/; do
        scene="$(basename "$scene_dir")"
        if ! cp "${scene_dir}disp0GT.pfm" "${output_dir}/${scene}/"; then
            log_error "  Could not copy the ground truth of ${scene}"
            return 1
        fi
    done
    rm -rf "$extract_dir"
    touch "${output_dir}/.complete-truth"
}

# Determine which resolutions to download
res_list=()
case $RESOLUTIONS in
    Q)   res_list=("Q") ;;
    H)   res_list=("H") ;;
    F)   res_list=("F") ;;
    all) res_list=("Q" "H" "F") ;;
esac

log_info "Downloading Middlebury Stereo Dataset..."
log_info "Resolutions: ${res_list[*]}"
log_info "Target: ${MDB_DIR}"
echo ""

scenes=0
failed=0

for res in "${res_list[@]}"; do
    log_info "Processing MiddEval3-${res}..."
    { download_resolution "$res" && download_ground_truth "$res"; } || ((++failed))
    echo ""
done

# Summary
if [[ $failed -gt 0 ]]; then
    log_error "Failed: $failed of ${#res_list[@]} resolutions"
    exit 1
fi
log_info "========================================"
log_info "MDB Dataset Setup Complete"
log_info "========================================"
log_info "Downloaded: $scenes scenes"
log_info "Location: ${MDB_DIR}"
echo ""
log_info "To use in Bazel builds, add to your target:"
echo '    data = ["//resources/datasets:mdb_q"]  # or mdb_h, mdb_f'
