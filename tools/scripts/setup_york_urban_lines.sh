#!/bin/bash
# =============================================================================
# setup_york_urban_lines.sh - Every line in the York Urban photos
# =============================================================================
#
# This script downloads the annotation that Cho, Yuille and Lee made of the 102
# York Urban photos, and converts it to CSV files for the GroundTruthLoader API.
# York Urban's own annotation (setup_york_urban.sh) holds the 12,122 main lines
# of the buildings and rooms; this one marks every line, 69,021 of them, and
# serves to tune the detector presets.
#
# Source: https://github.com/NamgyuCho/Linelet-code-and-YorkUrban-LineSegment-DB
# Reference: Cho, Yuille & Lee, "A Novel Linelet-Based Representation for Line
#            Segment Detection", TPAMI 2018; Denis, Elder & Estrada, ECCV 2008
#
# License: No license stated by the authors; cite both papers.
#   The data is not part of LineExtraction, is not covered by its MIT
#   license and is never committed. Check the current terms at
#   https://github.com/NamgyuCho/Linelet-code-and-YorkUrban-LineSegment-DB
#   before using it, and in particular before publishing results or using it
#   commercially.
#
# Usage:
#   ./tools/scripts/setup_york_urban_lines.sh [OPTIONS]
#
# Options:
#   --file <path>  Use an archive downloaded by hand (YorkUrban-LineSegment.zip)
#   --help         Show this help message
#
# Output:
#   resources/datasets/YorkUrban/images/             - 102 JPEG images
#   resources/datasets/YorkUrban/annotations_lines/  - MATLAB annotations
#   resources/datasets/ground_truth/york_urban_lines_gt.csv        - all photos
#   resources/datasets/ground_truth/york_urban_lines_train_gt.csv  - 51 to search on
#   resources/datasets/ground_truth/york_urban_lines_test_gt.csv   - the other 51
#
# =============================================================================

set -euo pipefail

echo "NOTE: this dataset is third-party data, not covered by LineExtraction's"
echo "      MIT license. Terms: No license stated by the authors; cite Cho et al. 2018"
echo "      and Denis et al. 2008. Check"
echo "      https://github.com/NamgyuCho/Linelet-code-and-YorkUrban-LineSegment-DB before use."

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
DATASET_DIR="${WORKSPACE_ROOT}/resources/datasets/YorkUrban"
MAT_DIR="${DATASET_DIR}/annotations_lines"
GT_DIR="${WORKSPACE_ROOT}/resources/datasets/ground_truth"
DOWNLOAD_URL="https://www.dropbox.com/s/irpeiejekbgy383/YorkUrban-LineSegment.zip?dl=1"

show_help() {
    sed -n '/^# Usage:/,/^# =====/p' "$0" | sed '$d; s/^# \{0,1\}//'
}

fail() {
    echo "ERROR: $1" >&2
    exit 1
}

ARCHIVE=""
while [[ $# -gt 0 ]]; do
    case $1 in
        --file)
            [[ $# -ge 2 ]] || fail "--file needs a path"
            ARCHIVE="$2"
            [[ -f "$ARCHIVE" ]] || fail "File not found: $ARCHIVE"
            shift 2
            ;;
        --help | -h)
            show_help
            exit 0
            ;;
        *)
            show_help >&2
            fail "Unknown option: $1"
            ;;
    esac
done

PYTHON3="python3"
if [[ -x "${WORKSPACE_ROOT}/.venv/bin/python3" ]]; then
    PYTHON3="${WORKSPACE_ROOT}/.venv/bin/python3"
fi
"$PYTHON3" -c "import scipy" 2>/dev/null \
    || fail "$PYTHON3 has no scipy, which reads the annotations: pip install scipy"

count() {
    find "$1" -maxdepth 1 -name "$2" 2>/dev/null | wc -l
}

if [[ -n "$ARCHIVE" || "$(count "$MAT_DIR" '*_GND.mat')" -ne 102 || "$(count "${DATASET_DIR}/images" '*.jpg')" -lt 102 ]]; then
    TMP_DIR="$(mktemp -d)"
    trap 'rm -rf "$TMP_DIR"' EXIT
    if [[ -z "$ARCHIVE" ]]; then
        ARCHIVE="${TMP_DIR}/lines.zip"
        echo "Downloading $DOWNLOAD_URL (97 MB)..."
        curl -fL --retry 3 --connect-timeout 30 --max-time 1200 -o "$ARCHIVE" "$DOWNLOAD_URL" \
            || fail "Download failed. Get the archive by hand and run: $0 --file <path>"
    fi
    unzip -q "$ARCHIVE" -d "${TMP_DIR}/extracted" \
        || fail "Not a ZIP archive: $ARCHIVE. Get it by hand and run: $0 --file <path>"
    [[ "$(count "${TMP_DIR}/extracted/LineSegmentAnnotation" '*_GND.mat')" -eq 102 ]] \
        || fail "The archive does not hold the 102 annotations"
    mkdir -p "$MAT_DIR" "${DATASET_DIR}/images"
    cp "${TMP_DIR}"/extracted/LineSegmentAnnotation/*_GND.mat \
        "${TMP_DIR}/extracted/ECCV_TrainingAndTestImageNumbers.mat" "$MAT_DIR"
    cp "${TMP_DIR}"/extracted/pic_only/*.jpg "${DATASET_DIR}/images"
fi

# Always, because the converter may have changed since the CSV files were written.
mkdir -p "$GT_DIR"
for split in all train test; do
    name="york_urban_lines_${split}_gt.csv"
    "$PYTHON3" "${SCRIPT_DIR}/convert_ground_truth.py" --dataset york_urban_lines \
        --split "$split" --input-dir "$MAT_DIR" --image-dir "${DATASET_DIR}/images" \
        --output "${GT_DIR}/${name/_all/}"
done
