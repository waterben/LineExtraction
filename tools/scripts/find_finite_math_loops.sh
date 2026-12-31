#!/usr/bin/env bash
# =============================================================================
# find_finite_math_loops.sh - Loops that are only vectorized with finite math
# =============================================================================
#
# The release build keeps NaN and infinity working (-fno-finite-math-only), and
# with that GCC does not vectorize some loops. This script builds the given
# targets twice, as --config=release does and with -ffinite-math-only, and lists
# the loops of libs/ that GCC vectorizes in the second build alone. GCC only:
# it reads the output of -fopt-info-vec-optimized.
#
# Usage:
#   ./tools/scripts/find_finite_math_loops.sh [target...]
#
# Without targets: //libs/... and //evaluation/performance:eval_performance
# =============================================================================

set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/../.."

targets=("$@")
if [[ ${#targets[@]} -eq 0 ]]; then
    targets=(//libs/... //evaluation/performance:eval_performance)
fi

work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

# The vectorized loops of libs/, one file:line:column per line. $1 are further
# compiler flags. The define changes with every run, so that Bazel compiles the
# repository's files again and GCC reports their loops again.
vectorized() {
    bazel build --config=release --keep_going --color=no --curses=no \
        --experimental_ui_max_stdouterr_bytes=-1 \
        "--per_file_copt=^//.*@-fopt-info-vec-optimized,-DLSFM_VEC_REPORT=$$$1" \
        "${targets[@]}" 2>"$work/log" || {
        tail -30 "$work/log" >&2
        return 1
    }
    # a header is read through the include folder Bazel makes for its library
    sed -nE 's|^(.*/)?(libs/[^:]+:[0-9]+:[0-9]+): optimized: loop vectorized.*|\2|p' "$work/log" \
        | sed -E 's|^libs/([^/]+)/_virtual_includes/[^/]+/|libs/\1/include/|' \
        | sort -u
}

vectorized "" >"$work/release"
vectorized ",-ffinite-math-only" >"$work/finite"

echo "vectorized loops of libs/: $(wc -l <"$work/release") in the release build," \
    "$(wc -l <"$work/finite") with finite math"
echo "vectorized with finite math only:"
comm -13 "$work/release" "$work/finite"
