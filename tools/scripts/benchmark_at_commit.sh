#!/bin/bash
# =============================================================================
# benchmark_at_commit.sh - Run a measurement against an older library
# =============================================================================
#
# Checks an older commit out into a git worktree of its own, copies today's
# measurement programs into it and runs one of them with Bazel, so that the
# "before" values of a report can be repeated. The library is the one of the
# commit, the program the one of this checkout, including uncommitted changes.
#
# Usage:
#   ./tools/scripts/benchmark_at_commit.sh [OPTIONS] <commit> <target> [-- <arguments>]
#
# Options:
#   --overlay <path>[:<to>]
#                     Copy this file or folder of the checkout into the worktree,
#                     to the same place or to <to>. May be given several times.
#                     Default: evaluation/changes
#   --no-overlay      Copy nothing: run the program as it was at the commit
#   --keep            Keep the worktree and its Bazel output for a second run,
#                     which sets the worktree back to the commit first
#   --help            Show this help message
#
# The arguments go to the program. A path among them has to be absolute, since
# the program runs in the worktree. Datasets downloaded into resources/datasets
# are linked into the worktree, so targets that read them find them.
#
# The worktree is made in $TMPDIR, or /tmp, and removed with its Bazel output
# at the end. A second build of the same commit takes what it can from a Bazel
# disk cache, if one is set up.
#
# Example:
#   ./tools/scripts/benchmark_at_commit.sh 4e626d48 //evaluation/changes:rcmg_eval
#
# Environment:
#   BAZEL   The Bazel command, default "bazel"
# =============================================================================

set -euo pipefail

show_help() {
    sed -n '/^# Usage:/,/^# =====/p' "$0" | sed '$d; s/^# \{0,1\}//'
}

fail() {
    echo "ERROR: $1" >&2
    exit 1
}

overlays=()
overlay_given=0
keep=0
while [[ $# -gt 0 ]]; do
    case $1 in
        --overlay)
            [[ $# -ge 2 ]] || fail "--overlay needs a path"
            overlays+=("$2")
            overlay_given=1
            shift 2
            ;;
        --no-overlay)
            overlays=()
            overlay_given=1
            shift
            ;;
        --keep)
            keep=1
            shift
            ;;
        --help | -h)
            show_help
            exit 0
            ;;
        -*)
            show_help >&2
            fail "Unknown option: $1"
            ;;
        *)
            break
            ;;
    esac
done
[[ $# -ge 2 ]] || {
    show_help >&2
    exit 2
}
commit="$1"
target="$2"
shift 2
[[ "${1:-}" != "--" ]] || shift
[[ $overlay_given -eq 1 ]] || overlays=(evaluation/changes)

root="$(git -C "$(dirname "${BASH_SOURCE[0]}")" rev-parse --show-toplevel)"
bazel="${BAZEL:-bazel}"

for overlay in ${overlays[@]+"${overlays[@]}"}; do
    for path in "${overlay%%:*}" "${overlay#*:}"; do
        [[ -n "$path" && "$path" != /* && "/$path/" != *"/../"* && "/$path/" != "/./" ]] ||
            fail "--overlay takes paths inside the repository: $overlay"
    done
    [[ -e "$root/${overlay%%:*}" ]] || fail "--overlay: no such file or folder: ${overlay%%:*}"
done

# A shallow clone, as CI and a cloud session have, may lack the commit
if ! sha="$(git -C "$root" rev-parse --verify --quiet "$commit^{commit}")"; then
    # a short hash cannot be fetched by itself, so the whole history is
    if [[ "$(git -C "$root" rev-parse --is-shallow-repository)" == true ]]; then
        git -C "$root" fetch --quiet --unshallow origin
    else
        git -C "$root" fetch --quiet origin
    fi
    sha="$(git -C "$root" rev-parse --verify --quiet "$commit^{commit}")" || fail "No such commit: $commit"
fi

worktree="${TMPDIR:-/tmp}/lineextraction-at-${sha:0:12}"

cleanup() {
    if [[ $keep -eq 1 ]]; then
        echo "The worktree stays in $worktree; remove it with: git worktree remove --force $worktree" >&2
        return
    fi
    if [[ -d "$worktree" ]]; then
        (cd "$worktree" && "$bazel" clean --expunge && "$bazel" shutdown) >/dev/null 2>&1 || true
        git -C "$root" worktree remove --force "$worktree"
    fi
}

# A destination of an overlay has to stay in the worktree: removing or writing
# through a link would reach the files it points to
check_destination() {
    local path="$worktree" part parts
    IFS=/ read -ra parts <<<"$1"
    for part in "${parts[@]}"; do
        [[ -n "$part" && "$part" != . ]] || continue
        path+="/$part"
        [[ ! -L "$path" ]] || fail "--overlay: the destination goes through a link: $1"
    done
    [[ "$path" != "$worktree" ]] || fail "--overlay: the destination is the whole worktree: $1"
}

if [[ -e "$worktree" ]]; then
    # one that --keep left, set back to the commit, without the earlier overlays
    [[ "$(git -C "$worktree" rev-parse HEAD 2>/dev/null)" == "$sha" &&
        "$(git -C "$worktree" rev-parse --path-format=absolute --git-common-dir)" == "$(git -C "$root" rev-parse --path-format=absolute --git-common-dir)" &&
        "$(git -C "$worktree" rev-parse --path-format=absolute --git-dir)" != "$(git -C "$worktree" rev-parse --path-format=absolute --git-common-dir)" ]] ||
        fail "$worktree exists already"
    git -C "$worktree" reset --quiet --hard
    git -C "$worktree" clean --quiet -ffdx
else
    git -C "$root" worktree add --quiet --detach "$worktree" "$sha"
fi
trap cleanup EXIT

for overlay in ${overlays[@]+"${overlays[@]}"}; do
    check_destination "${overlay#*:}"
    to="$worktree/${overlay#*:}"
    rm -rf "${to:?}"
    mkdir -p "$(dirname "$to")"
    cp -R "$root/${overlay%%:*}" "$to"
done
# downloaded datasets, which git does not have and Bazel targets read
for data in "$root"/resources/datasets/*/; do
    linked="$worktree/resources/datasets/$(basename "$data")"
    if [[ -d "$data" && ! -e "$linked" ]]; then
        mkdir -p "$worktree/resources/datasets"
        ln -s "${data%/}" "$linked"
    fi
done
# the machine's own settings, such as the detected features
[[ ! -f "$root/.bazelrc.user" ]] || cp "$root/.bazelrc.user" "$worktree/"

echo "Running $target against the library of $(git -C "$root" log -1 --format='%h (%s)' "$sha")" >&2
cd "$worktree"
"$bazel" run -c opt "$target" -- "$@"
