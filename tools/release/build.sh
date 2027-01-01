#!/usr/bin/env bash
# Builds a release's files, each carrying the release's version, into one
# directory, with a SHA256SUMS beside them. Nothing it does changes the
# checkout: the Python package, where pyproject.toml declares a build
# system, is built from an export of HEAD with the version stamped into the
# export, and every Bazel wheel from the checkout with the version passed to
# Bazel. In this repository pyproject.toml only describes the development
# environment, and the `lsfm` wheel, with the bindings inside, is Bazel's
# //python:lsfm_wheel.
#
# Usage: tools/release/build.sh [--cuda] <version> <directory> [<prebuilt>]
#   --cuda       only the wheels a CUDA build changes, those whose version names
#                the toolkit, and no SHA256SUMS: the files another run takes
#                as <prebuilt>. It needs the toolkit
#                containers/packages/toolchain.env pins
#                (tools/dev/install-cuda.sh)
#   <version>    YYYY.MM.DD.N (tools/release/version.py)
#   <directory>  where the files go; created, and must be empty
#   <prebuilt>   a directory of wheels built elsewhere, for this version, to
#                ship beside the ones built here
#
# .github/workflows/release.yml runs it; run it locally to see what a release
# would ship.
set -euo pipefail

cuda=false
if [[ "${1:-}" == "--cuda" ]]; then
  cuda=true
  shift
fi
if [[ $# -lt 2 || $# -gt 3 ]]; then
  echo "usage: $0 [--cuda] <version> <directory> [<prebuilt>]" >&2
  exit 2
fi
version="$1"
out="$2"
prebuilt=""
# Resolved before the script changes directory, and a failure if it is absent.
[[ $# -eq 3 ]] && prebuilt="$(cd -- "$3" && pwd)"

root="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")/../.." && pwd)"
cd "$root"

# The version is checked for its form only: whether it is tagged yet is the
# workflow's question, which a local trial run does not share.
wheel_version="$(python3 -m tools.release.version pep440 "$version")"

mkdir -p "$out"
out="$(cd -- "$out" && pwd)"
if [[ -n "$(ls -A "$out")" ]]; then
  echo "error: $out is not empty" >&2
  exit 1
fi

work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

# The Python package: a wheel and a source distribution, from the committed
# tree. `uv version --frozen` stamps the export's pyproject.toml and leaves
# uv.lock alone, so the build reads the locked resolution.
if ! "$cuda" && grep -q '^\[build-system\]' pyproject.toml; then
  echo "=== Python package ${wheel_version} ==="
  git archive HEAD | tar -x -C "$work"
  (cd "$work" && uv version --frozen "$version" >/dev/null && uv build --wheel --sdist --out-dir dist)
  cp "$work"/dist/*.whl "$work"/dist/*.tar.gz "$out/"
fi

# The C++ bindings' wheels. PROJECT_VERSION is the make variable every
# project_pybind_wheel reads (tools/bazel/pybind.bzl); `bazel query` takes no
# build option, so it is given to the build and to cquery only. The wheels
# are looked for under the C++ roots, tools/cpp/roots.txt, and python/.
echo "=== Bindings wheels ${wheel_version} ==="
universe="$(python3 -m tools.cpp.roots --universe) + //python/..."
targets="kind(\"^py_wheel rule\$\", $universe)"
# A wheel whose version does not name the toolkit, such as the contrib one and
# the Line Analyzer's, is the same with CUDA and without: the build without CUDA
# makes it.
"$cuda" && targets="attr(version, \"CUDA_LOCAL_VERSION\", $targets)"
# The query runs as a command of its own, so its failure stops the release
# instead of leaving the list empty and shipping no bindings.
query="$(bazel query "$targets")"
mapfile -t wheels < <(printf '%s\n' "$query" | sed '/^$/d')
if [[ ${#wheels[@]} -gt 0 ]]; then
  # Bazel's default compiles without optimization, which makes the detectors
  # several times slower. The CUDA flag either way: a .bazelrc.user on a machine
  # with a toolkit turns it on, and the CPU wheel would then be a second CUDA one.
  flags=(--config=release "--define=PROJECT_VERSION=${wheel_version}" "--//tools/bazel/features:cuda=$cuda")
  bazel build "${flags[@]}" "${wheels[@]}"
  execroot="$(bazel info "${flags[@]}" execution_root)"
  # cquery takes one expression, so several wheels are given as a set. Like the
  # query above it is a command of its own, so that its failure is seen.
  built="$(bazel cquery "${flags[@]}" --output=files "set(${wheels[*]})")"
  while read -r file; do cp "$execroot/$file" "$out/"; done <<<"$built"
fi

if [[ -n "$prebuilt" ]]; then
  echo "=== Prebuilt wheels ==="
  # Each must be of this version: a leftover of another one never ships.
  shopt -s nullglob
  prebuilt_wheels=("$prebuilt"/*.whl)
  if [[ ${#prebuilt_wheels[@]} -eq 0 ]]; then
    echo "error: no wheel in $prebuilt" >&2
    exit 1
  fi
  for wheel in "${prebuilt_wheels[@]}"; do
    case "$(basename "$wheel")" in
      *-"$wheel_version"-* | *-"$wheel_version"+*) cp "$wheel" "$out/" ;;
      *)
        echo "error: $wheel is not of version $wheel_version" >&2
        exit 1
        ;;
    esac
  done
fi

if "$cuda"; then
  ls -l "$out"
  exit 0
fi

# A selection with neither stack has no files to ship; its release is the tag
# and the notes alone.
mapfile -t files < <(cd "$out" && find . -maxdepth 1 -type f -printf '%f\n' | sort)
if [[ ${#files[@]} -eq 0 ]]; then
  echo "=== no files to ship ==="
  exit 0
fi
(cd "$out" && sha256sum "${files[@]}" >"$work/SHA256SUMS")
mv "$work/SHA256SUMS" "$out/SHA256SUMS"
echo "=== ${out} ==="
cat "$out/SHA256SUMS"
