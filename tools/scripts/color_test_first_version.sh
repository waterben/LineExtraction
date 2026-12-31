#!/bin/bash
# =============================================================================
# color_test_first_version.sh - The thesis' color tests as first committed
# =============================================================================
#
# Builds the two color tests of the thesis with the headers of the commit that
# added them in January 2019, against the OpenCV and Eigen that Bazel builds
# today, and runs them on the 500 images of BSDS500 in one folder.
#
# The programs of that time need changes to compile: std::filesystem for
# Boost's, OpenCV's current names, and no wait for a key at the end.
#
# Usage:
#   ./tools/scripts/color_test_first_version.sh [<output folder>]
#
# The tables are color_test_sobel.csv and color_test_rcmg.csv in the output
# folder, which defaults to results/color_test_first_version.
#
# Environment:
#   BAZEL   The Bazel command, default "bazel"
# =============================================================================

set -euo pipefail

commit=91fc04ae
bazel=${BAZEL:-bazel}
root=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)
out=${1:-$root/results/color_test_first_version}
mkdir -p "$out"
out=$(cd "$out" && pwd)

git -C "$root" cat-file -e "$commit^{commit}" 2>/dev/null || {
    echo "ERROR: commit $commit is not here; a shallow clone needs 'git fetch --unshallow'" >&2
    exit 1
}

package=$(mktemp -d "$root/evaluation/first_version.XXXXXX")
images=$(mktemp -d)
trap 'rm -rf "$package" "$images"' EXIT
name=${package##*/}

git -C "$root" archive "$commit" include evaluation/old/color_test.cpp evaluation/old/color_test_2.cpp |
    tar -x -C "$package"
grep -rl 'opencv/cv\.hpp' "$package" | xargs sed -i 's|<opencv/cv\.hpp>|<opencv2/opencv.hpp>|'
sed -i \
    -e 's|#include <boost/filesystem.hpp>|#include <algorithm>\n#include <cctype>\n#include <filesystem>|' \
    -e '/boost\/algorithm/d' \
    -e 's/namespace fs = boost::filesystem;/namespace fs = std::filesystem;/' \
    -e 's/boost::algorithm::to_lower(ext);/for (char\& c : ext) c = static_cast<char>(std::tolower(c));/' \
    -e 's/CV_RGB2GRAY/cv::COLOR_RGB2GRAY/' \
    -e 's/std::cin >> c;/c = 0;/' \
    -e 's/3, 0\.03, 0\.06, 3, true);/3, 0.03, 0.06, 3, false);/' \
    -e 's/nms, 1, 0\.03, 0\.06, 3, true);/nms, 1, 0.03, 0.06, 3, false);/' \
    "$package"/evaluation/old/color_test*.cpp

cat >"$package/BUILD.bazel" <<'BUILD'
load("@rules_cc//cc:defs.bzl", "cc_binary")

[cc_binary(
    name = name,
    srcs = ["evaluation/old/%s.cpp" % name] + glob(["include/**/*.h*"]),
    copts = [
        "-I%s/include" % package_name(),
        "-w",
        "-std=c++17",
    ],
    data = ["@bsds500//:all"],
    deps = [
        "@eigen",
        "@opencv",
    ],
) for name in [
    "color_test",
    "color_test_2",
]]
BUILD

cd "$root"
"$bazel" build -c opt "//evaluation/$name:color_test" "//evaluation/$name:color_test_2"

bin=$root/bazel-bin/evaluation/$name
# the programs read one folder without its subfolders
find -L "$bin/color_test.runfiles" -name '*.jpg' -exec cp -t "$images" {} +

for program in color_test:color_test_sobel color_test_2:color_test_rcmg; do
    work=$(mktemp -d)
    (cd "$work" && "$bin/${program%:*}" "$images" </dev/null)
    mv "$work/data.csv" "$out/${program#*:}.csv"
    rm -rf "$work"
done
echo "The tables are in $out"
