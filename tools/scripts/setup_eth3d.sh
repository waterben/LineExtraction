#!/bin/bash
# =============================================================================
# setup_eth3d.sh - Download ETH3D multi-view stereo benchmark data
# =============================================================================
#
# Downloads selected scenes from the ETH3D multi-view stereo benchmark.
# These provide calibrated multi-view image sets with ground truth point
# clouds for evaluating 3D line reconstruction. With --depth it also downloads
# the laser-scanned depth of the photos, which evaluation/python's
# line_graph_benchmark needs.
#
# The archives are .7z format hosted at https://www.eth3d.net/data/.
# Extraction uses p7zip (7z) if available, otherwise falls back to the
# py7zr Python package (auto-installed into the project venv).
#
# Source: https://www.eth3d.net/
# Reference: Schops et al., "A Multi-View Stereo Benchmark with
#   High-Resolution Images and Multi-Camera Videos", CVPR 2017.
#
# License: CC BY-NC-SA 4.0: non-commercial use only, share-alike.
#   The data is not part of LineExtraction, is not covered by its MIT
#   license and is never committed. Check the current terms at
#   https://www.eth3d.net/ before using it, and in particular
#   before publishing results or using it commercially.
#
# Usage:
#   ./tools/scripts/setup_eth3d.sh [OPTIONS]
#
# Options:
#   --scenes LIST       Comma-separated scene names
#                       (default: courtyard,delivery_area,electro)
#   --depth             Also download the depth maps, training scenes only.
#                       This triples the download (about 1.3 GB a scene) and
#                       leaves about 6 MB per photo.
#   --type TYPE         "training" or "test" (default: training)
#   --clean             Remove existing data before download
#   --skip-checksum     Bypass SHA-256 verification (use only to obtain initial hash)
#   --help              Show this help message
#
# Output:
#   resources/datasets/ETH3D/<scene>/images/       - Multi-view images
#   resources/datasets/ETH3D/<scene>/dslr_calibration_undistorted/
#                                                  - Calibration as provided
#   resources/datasets/ETH3D/<scene>/cameras.json  - Converted camera params
#                                                    and pairs of photos
#   resources/datasets/ETH3D/<scene>/depth/        - Depth of the undistorted
#                                                    photos (--depth)
#
# =============================================================================

set -euo pipefail

echo "NOTE: this dataset is third-party data, not covered by LineExtraction's"
echo "      MIT license. Terms: CC BY-NC-SA 4.0: non-commercial use only, share-alike."
echo "      Check https://www.eth3d.net/ before use."

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
DATASET_DIR="${WORKSPACE_ROOT}/resources/datasets/ETH3D"
VENV_PYTHON="${WORKSPACE_ROOT}/.venv/bin/python"
CONVERTER="${SCRIPT_DIR}/convert_eth3d.py"

# Defaults
SCENES="courtyard,delivery_area,electro"
SPLIT="training"
CLEAN=false
WITH_DEPTH=false
SKIP_CHECKSUM=false

# ETH3D download base URL
BASE_URL="https://www.eth3d.net/data"

# SHA-256 checksums of the archives, by name. ETH3D publishes none: these were
# taken from downloads on 2026-12-22. For another scene, run
#   sha256sum <archive>
# after a trusted download, or pass --skip-checksum.
declare -A ARCHIVE_SHA256=(
    ["courtyard_dslr_depth"]="c0a149fd43c3f3aaad2ea12cd070613ceb8b4835f115eeb2557cd8212c862639"
    ["courtyard_dslr_jpg"]="91addd6e1f8be6d68ebac1c967ca934c06e8acaeee002d7cd9480fc223a37aef"
    ["courtyard_dslr_undistorted"]="9dc3126363bc89b229e2b564c7725f1b858a52b46a5452ccfb9e9eb8e72ba26d"
    ["delivery_area_dslr_depth"]="e6edc65b5b6de343876382040c839405eef79abed33319aa377883f4ddc5775a"
    ["delivery_area_dslr_jpg"]="f8190ebdf670935fb93ed2a6e66210a2bcc4633b6f698033855a75cac254f973"
    ["delivery_area_dslr_undistorted"]="9acf5efec4b99a69b89ebb87b403259730756c1a510307c92e5f2ce2d22658f3"
    ["electro_dslr_depth"]="6bc610ebaca28411992100d07fed6d06e878b5fdd328f5a5bdfee5a8e2ad12aa"
    ["electro_dslr_jpg"]="79458010d309828aa59daa62e8b7cd88edd7cd5bd282d614b3e1da11bbb7f357"
    ["electro_dslr_undistorted"]="0d2bc31fec0032b8fb20703abba8e45ef7a395c13d2d3476adc1f4dd4ffd7d8b"
    ["facade_dslr_depth"]="f44b013efed624fb90b5e10e651ef3dd750cf621017db021c5b7dfcff868131d"
    ["facade_dslr_jpg"]="d9570f38fcb026b6a10946b83fa42b7bd7ff40ed7ead044aab4fd0364329a13b"
    ["facade_dslr_undistorted"]="046e577388db0633eeb2d8d72da6a2de53857434b4a7a98e4c97485795f9ce82"
    ["kicker_dslr_depth"]="fbb7f269604edf78a3f28733d6aa4153d829c41d0fc3dc325d7d4d0c93d0325f"
    ["kicker_dslr_jpg"]="b0d0d73accc6fc8fa87db81fc8053d4c27ca5cbb776982533f30149d929fe493"
    ["kicker_dslr_undistorted"]="cc4ee2c119f296dc8f8fbce97fd76a25ce2f21d983bf81b2ca0f7849949fc070"
    ["office_dslr_depth"]="aa2e421079eff69a25332e41c81f2f7ecfea54de97bd30f49e2435cc7c700d8b"
    ["office_dslr_jpg"]="bc2bfdf784b0cb8139832b8339ad533be022901a635969fefe9d8bc2b9fff07d"
    ["office_dslr_undistorted"]="316c0c10c79cc173e4b5c26102fed3caedbde7e1865fd896ae15423f0f8cf04c"
    ["pipes_dslr_depth"]="12300888d47911d453727c439072ea1da309f307ed443a5c43abb53bdee6c628"
    ["pipes_dslr_jpg"]="e2f81386e24dbefcd7090b02431e510b288f61df69591c04fb483056ad0f6ab6"
    ["pipes_dslr_undistorted"]="718981351c14e84759fcc73215e7251fce93d6e9ea1fe24f9e15f1028232c12c"
    ["terrace_dslr_depth"]="eadb9463742d3fcf8824938804c91f0e43591b775f6feb7ccfede770ee4819ea"
    ["terrace_dslr_jpg"]="7b0e31d726fe2d085f5b17b58fb73faa38bfcda1ff00367e841b492fc3192afb"
    ["terrace_dslr_undistorted"]="586980a32f660bbe1f5107f031246440347ad4ce8d0d0e863e829e818c66d957"
)

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m'

log_info()  { echo -e "${GREEN}[INFO]${NC} $1"; }
log_warn()  { echo -e "${YELLOW}[WARN]${NC} $1"; }
log_error() { echo -e "${RED}[ERROR]${NC} $1"; }
log_step()  { echo -e "${BLUE}[STEP]${NC} $1"; }

show_help() {
    sed -n '5,/^set /{/^#/s/^# \{0,1\}//p}' "$0"
    exit 0
}

# Parse arguments
while [[ $# -gt 0 ]]; do
    case $1 in
        --scenes)
            SCENES="$2"
            shift 2
            ;;
        --type)
            SPLIT="$2"
            shift 2
            ;;
        --depth)
            WITH_DEPTH=true
            shift
            ;;
        --clean)
            CLEAN=true
            shift
            ;;
        --skip-checksum)
            SKIP_CHECKSUM=true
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

# --------------------------------------------------------------------------
# Pre-flight checks
# --------------------------------------------------------------------------

if ! command -v curl &> /dev/null && ! command -v wget &> /dev/null; then
    log_error "Neither curl nor wget found. Install one and retry."
    exit 1
fi

if ! "$VENV_PYTHON" -c "import numpy" 2> /dev/null; then
    log_error "No Python venv with numpy found; run 'uv sync' and then this script again."
    exit 1
fi

if [[ "$WITH_DEPTH" == true ]] && [[ "$SPLIT" != "training" ]]; then
    log_error "ETH3D has depth for its training scenes only."
    exit 1
fi

# Determine extraction method for .7z archives.
USE_7Z=false
USE_PY7ZR=false

if command -v 7z &> /dev/null; then
    USE_7Z=true
elif command -v 7za &> /dev/null; then
    USE_7Z=true          # 7za is CLI-compatible with 7z
elif [[ -x "$VENV_PYTHON" ]]; then
    if "$VENV_PYTHON" -c "import py7zr" 2>/dev/null; then
        USE_PY7ZR=true
    else
        log_warn "py7zr not found in venv — installing..."
        if command -v uv &> /dev/null; then
            uv pip install --quiet py7zr
        else
            "$VENV_PYTHON" -m pip install --quiet py7zr
        fi
        if "$VENV_PYTHON" -c "import py7zr" 2>/dev/null; then
            USE_PY7ZR=true
        else
            log_error "Failed to install py7zr. Install p7zip-full or py7zr manually."
            exit 1
        fi
    fi
else
    log_error "No .7z extraction tool found."
    log_error "Install p7zip-full (apt install p7zip-full) or set up the Python venv."
    exit 1
fi

download_file() {
    local url="$1"
    local dest="$2"
    if command -v curl &> /dev/null; then
        curl -fSL -o "$dest" "$url"
    else
        wget -O "$dest" "$url"
    fi
}

# Verify a downloaded archive against an expected SHA-256 hash.
# Usage: verify_sha256 <archive_path> <expected_sha256> <scene_name>
# Pass empty expected_sha256 to require --skip-checksum.
verify_sha256() {
    local archive="$1"
    local expected="$2"
    local label="$3"

    if [[ "${SKIP_CHECKSUM}" == "true" ]]; then
        log_warn "  Checksum verification skipped for ${label} (--skip-checksum)."
        return 0
    fi

    if [[ -z "${expected}" ]]; then
        log_error "  No SHA-256 checksum configured for ${label}."
        log_error "  Run: sha256sum \"${archive}\" and add the hash to ARCHIVE_SHA256 in this script."
        log_error "  Re-run with --skip-checksum to bypass temporarily."
        rm -f "${archive}"
        return 1
    fi

    local actual
    if command -v sha256sum &>/dev/null; then
        actual=$(sha256sum "${archive}" | awk '{print $1}')
    elif command -v shasum &>/dev/null; then
        actual=$(shasum -a 256 "${archive}" | awk '{print $1}')
    else
        log_warn "  Neither sha256sum nor shasum found — skipping checksum for ${label}."
        return 0
    fi

    if [[ "${actual}" != "${expected}" ]]; then
        log_error "  Checksum mismatch for ${label}!"
        log_error "    Expected: ${expected}"
        log_error "    Actual:   ${actual}"
        rm -f "${archive}"
        return 1
    fi
    log_info "  Checksum OK for ${label}."
}

# Usage: extract_7z <archive> <directory> [path in the archive]
extract_7z() {
    local archive="$1"
    local dest_dir="$2"
    local only=("${@:3}")
    if [[ "$USE_7Z" == true ]]; then
        if command -v 7z &> /dev/null; then
            7z x -o"$dest_dir" -y "$archive" "${only[@]}" > /dev/null
        else
            7za x -o"$dest_dir" -y "$archive" "${only[@]}" > /dev/null
        fi
    elif [[ "$USE_PY7ZR" == true ]]; then
        "$VENV_PYTHON" -c "
import py7zr, sys
with py7zr.SevenZipFile(sys.argv[1], 'r') as z:
    only = sys.argv[3:]
    names = [n for n in z.getnames() if not only or n.startswith(only[0] + '/')]
    z.extract(sys.argv[2], targets=names)
" "$archive" "$dest_dir" "${only[@]}"
    fi
}

# Download, check and unpack one archive of a scene into its directory.
# Usage: fetch_archive <scene> <kind> [path in the archive]
fetch_archive() {
    local scene="$1"
    local name="$1_dslr_$2"
    local archive="${DATASET_DIR}/${name}.7z"
    local unpacked="${DATASET_DIR}/${name}"

    log_info "  Fetching ${BASE_URL}/${name}.7z..."
    if ! download_file "${BASE_URL}/${name}.7z" "$archive"; then
        rm -f "$archive"
        log_warn "  Download failed for ${name}."
        log_warn "  See: https://www.eth3d.net/datasets"
        return 1
    fi
    verify_sha256 "$archive" "${ARCHIVE_SHA256[$name]:-}" "$name" || exit 1

    log_info "  Extracting ${name}.7z..."
    rm -rf "$unpacked"
    # "set -e" does not hold in here, since the caller tests the result.
    if ! extract_7z "$archive" "$unpacked" "${@:3}"; then
        rm -rf "$archive" "$unpacked"
        log_error "  Extraction failed for ${name}."
        return 1
    fi
    rm -f "$archive"
    # Every archive holds one folder named after the scene.
    local folder target
    for folder in "${unpacked}/${scene}"/*; do
        target="${DATASET_DIR}/${scene}/$(basename "$folder")"
        if ! rm -rf "$target" || ! mv "$folder" "$target"; then
            rm -rf "$unpacked"
            log_error "  Cannot write ${target}."
            return 1
        fi
    done
    rm -rf "$unpacked"
}

# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------

if [[ "$CLEAN" == true ]] && [[ -d "$DATASET_DIR" ]]; then
    log_warn "Cleaning existing ETH3D data..."
    rm -rf "$DATASET_DIR"
fi

mkdir -p "$DATASET_DIR"

IFS=',' read -ra SCENE_ARRAY <<< "$SCENES"

FAILED=()
for scene in "${SCENE_ARRAY[@]}"; do
    scene_dir="${DATASET_DIR}/${scene}"
    marker="${scene_dir}/.download_complete"
    depth_marker="${scene_dir}/.depth_complete"

    log_step "Setting up scene: ${scene}"
    mkdir -p "$scene_dir"
    if [[ -f "$marker" ]]; then
        log_info "  Photos already downloaded."
    else
        if ! fetch_archive "$scene" undistorted; then
            FAILED+=("$scene")
            continue
        fi
        touch "$marker"
    fi

    # The depth belongs to the original, distorted photos, so it needs their
    # calibration, which only comes with these photos.
    convert_args=()
    if [[ "$WITH_DEPTH" == true ]] && [[ -f "$depth_marker" ]]; then
        log_info "  Depth already downloaded."
    elif [[ "$WITH_DEPTH" == true ]]; then
        if ! fetch_archive "$scene" depth || ! fetch_archive "$scene" jpg "${scene}/dslr_calibration_jpg"; then
            FAILED+=("$scene")
            continue
        fi
        convert_args+=(--depth)
    fi

    log_info "  Converting the calibration..."
    if ! "$VENV_PYTHON" "$CONVERTER" "$scene_dir" "${convert_args[@]}"; then
        FAILED+=("$scene")
        continue
    fi
    if [[ ${#convert_args[@]} -gt 0 ]]; then
        # 97 MB per photo, resampled into depth/ by now
        rm -rf "${scene_dir}/ground_truth_depth" "${scene_dir}/dslr_calibration_jpg"
        touch "$depth_marker"
    fi
    log_info "  Scene ${scene} ready."
done

log_info "ETH3D setup complete."
log_info "Data directory: ${DATASET_DIR}"
echo ""
echo "Available scenes:"
for scene in "${SCENE_ARRAY[@]}"; do
    scene_dir="${DATASET_DIR}/${scene}"
    depth_marker="${scene_dir}/.depth_complete"
    if [[ -d "$scene_dir" ]]; then
        n_images=$(find "$scene_dir" -name "*.JPG" -o -name "*.jpg" -o -name "*.png" 2>/dev/null | wc -l)
        has_json="no"
        [[ -f "${scene_dir}/cameras.json" ]] && has_json="yes"
        has_depth="no"
        [[ -f "${depth_marker}" ]] && has_depth="yes"
        echo "  ${scene}: ${n_images} images, cameras.json: ${has_json}, depth: ${has_depth}"
    fi
done
if [[ ${#FAILED[@]} -gt 0 ]]; then
    log_error "Not set up: ${FAILED[*]}"
    exit 1
fi
