#!/bin/bash
# =============================================================================
# prepare_mdb_benchmark.sh - Name the Middlebury images for eval_performance
# =============================================================================
#
# Keeps the left image of each scene but ArtL, Computer and Teddy, 27 per
# resolution. With --thesis-scenes it keeps the 20 of the thesis' run time
# tables, without the scenes that repeat another one in other light, exposure or
# rectification. The benchmark names its rows
# by file name, and every scene calls its left image im0.png, so each one is
# renamed to MDB-{Q|H|F}_<scene>.png.
#
# This changes the downloaded copy in resources/datasets/MDB: the right images
# and the scenes left out are deleted, so the stereo programs no longer run on it.
# `setup_mdb_dataset.sh --clean` brings it back.
#
# Usage:
#   ./tools/scripts/setup_mdb_dataset.sh
#   ./tools/scripts/prepare_mdb_benchmark.sh [--thesis-scenes]
# =============================================================================

set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
data="$root/resources/datasets/MDB"

drop=(ArtL Computer Teddy)
case "${1:-}" in
    "") ;;
    --thesis-scenes)
        drop+=(AustraliaP Classroom2E CrusadeP DjembeL MotorcycleE PianoL PlaytableP)
        ;;
    *)
        echo "usage: $0 [--thesis-scenes]" >&2
        exit 2
        ;;
esac

for resolution in Q H F; do
    folder="$data/MiddEval3-$resolution"
    [[ -d "$folder" ]] || continue
    for scene in "${drop[@]}"; do rm -rf "${folder:?}/$scene"; done
    for scene in "$folder"/*/; do
        name="$(basename "$scene")"
        [[ -f "$scene/im0.png" ]] || continue
        mv "$scene/im0.png" "$scene/MDB-${resolution}_$name.png"
        rm -f "$scene/im1.png"
    done
done
