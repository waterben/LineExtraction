#!/usr/bin/env bash
# Builds containers/dev.Dockerfile and checks that it provisions and runs, as a
# developer in the dev container starts: `make setup-deps`, `make doctor` (the
# installed tools against the pins) and a smoke run of the fast checks,
# `make agents-check lint format-check`, in one container so the environments
# `make setup-deps` creates are the ones the checks use. The full gate is not
# run again here: the proof or CI's gate already ran it on the same tree, and
# what only the image can show is that its toolchain installs and every tool
# starts; the gate's own run proves the code, in or out of the image. It runs
# in a copy of the staged tree and removes the image and the copy, pass or
# fail.
#
# Usage: tools/dev/dev-image-check.sh
set -euo pipefail

root="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")/../.." && pwd)"
cd "$root"

# One tag per run, so two checks on one Docker daemon never build, run or
# remove each other's image.
image="dev-image-check:$$-${RANDOM}${RANDOM}"

# Removes the image and the copy of the tree however far the run got: an image
# not built yet is not an error, and the trap is set before anything else can
# fail.
copy=""
cleanup() {
  docker rmi --force "$image" >/dev/null 2>&1 || true
  if [[ -n "$copy" ]]; then
    rm -rf "$copy"
  fi
}
trap cleanup EXIT

# The container gets a throwaway copy of the index's tree, never the live
# checkout: the inner `setup-deps` rewrites `.venv`, `node_modules` and
# `tools/openspec/node_modules`, which are gitignored, with paths and a pnpm
# store that do not exist on the host, and would break the host's own
# environments unnoticed. A clone keeps the real `.git` the inner checks need,
# and the staged diff makes it the tree `git write-tree` names, which is what
# a recorded proof covers. The image is built from that copy too, so an
# unstaged edit to the Dockerfile or an installer never reaches the image the
# proof names.
copy="$(mktemp -d)"
git clone --quiet --no-hardlinks "$root" "$copy/src"
git -C "$root" diff --cached --binary | git -C "$copy/src" apply --index --allow-empty
if [[ "$(git -C "$copy/src" write-tree)" != "$(git -C "$root" write-tree)" ]]; then
  echo "FAIL: the copy of the staged tree differs from the index" >&2
  exit 1
fi

docker build --file "$copy/src/containers/dev.Dockerfile" --tag "$image" "$copy/src"

# The caller owns the checkout, so the container runs as that uid with a
# scratch HOME rather than as the image's own user, and every cache the image
# points into that user's home is pointed into the scratch one instead. That
# uid has no passwd entry, so USER is set too: Bazel names its output base
# after the user and fails without one. LINEEXTRACTION_REQUIRE_OPENSPEC makes the
# inner `make agents-check` fail, rather than skip, when the OpenSpec schema contract
# cannot run.
docker run --rm --user "$(id -u):$(id -g)" \
  --env HOME=/tmp/home --env USER=ci \
  --env npm_config_store_dir=/tmp/home/.cache/pnpm/store \
  --env LINEEXTRACTION_REQUIRE_OPENSPEC=1 \
  --volume "$copy/src:/workspace" "$image" bash -c '
    set -euo pipefail
    python3 -m tools.ci.targets run setup-deps
    python3 -m tools.ci.targets run doctor
    python3 -m tools.ci.targets run agents-check lint format-check
  '

echo "dev image check: ok"
