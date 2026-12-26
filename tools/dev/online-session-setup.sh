#!/usr/bin/env bash
# Provisions a Claude Code cloud session, run by the SessionStart hook in
# .claude/settings.json. A no-op anywhere else, and it never fails the session:
# a missing tool is reported, and the session carries on without it.
set -uo pipefail

[[ "${CLAUDE_CODE_REMOTE:-}" == "true" ]] || exit 0

script_source="$(readlink -f -- "${BASH_SOURCE[0]}")"
root="$(cd -- "$(dirname -- "$script_source")/../.." && pwd)"

# Bazel's `online` configuration (.bazelrc), through the session's own
# ~/.bazelrc: never the checkout's .user.bazelrc, which a person may keep.
bazel_rc="${HOME:-/root}/.bazelrc"
grep -qxF 'common --config=online' "$bazel_rc" 2>/dev/null \
  || echo 'common --config=online' >>"$bazel_rc"

# One disk cache for the session, capped, so a second `ci-verify` or a
# rerun after a fix reuses every action the first one built instead of
# rebuilding the C++ tree. It lives outside the checkout and dies with the
# session; the cap keeps it inside the session's disk allowance.
bazel_cache="${HOME:-/root}/.cache/bazel-disk"
for line in "common --disk_cache=$bazel_cache" 'common --experimental_disk_cache_gc_max_size=10G'; do
  grep -qxF -- "$line" "$bazel_rc" 2>/dev/null || echo "$line" >>"$bazel_rc"
done

# The C++ packages the list names, installed where dpkg-query reports them
# missing: the C++ targets need them. Read as bootstrap.sh reads the list. A
# failed install is reported, never fatal, like the blocks around it.
mapfile -t cpp_packages < <(grep -vE '^[[:space:]]*(#|$)' "$root/containers/packages/ubuntu-cpp.txt")
missing_packages=()
for package in "${cpp_packages[@]+"${cpp_packages[@]}"}"; do
  [[ "$(dpkg-query -W -f='${db:Status-Status}' "$package" 2>/dev/null)" == "installed" ]] \
    || missing_packages+=("$package")
done
if [[ ${#missing_packages[@]} -gt 0 ]]; then
  # sudo -n fails at once instead of waiting on a password prompt; the root
  # path runs apt-get directly. apt-get never waits on a debconf question.
  as_root=()
  [[ "$(id -u)" -eq 0 ]] || as_root=(sudo -n)
  {
    echo "online-session-setup: installing ${missing_packages[*]} from containers/packages/ubuntu-cpp.txt"
    "${as_root[@]+"${as_root[@]}"}" env DEBIAN_FRONTEND=noninteractive apt-get update </dev/null \
      && "${as_root[@]+"${as_root[@]}"}" env DEBIAN_FRONTEND=noninteractive \
        apt-get install --yes --no-install-recommends "${missing_packages[@]}" </dev/null
  } >&2 || echo "online-session-setup: installing ${missing_packages[*]} from containers/packages/ubuntu-cpp.txt failed; without them the C++ targets will not run here, so report them as not run" >&2
fi

# Each target runs through tools/ci/targets.py: with make, or as the command
# .agents/project.toml maps it to where the repository keeps no Makefile.
run_target() {
  (cd "$root" && python3 -m tools.ci.targets run "$@")
}
{
  "$root/tools/dev/install-tools.sh" --prefix "$HOME/.local" \
    && export PATH="$HOME/.local/bin:$PATH" \
    && run_target setup-deps
} >&2 || echo "online-session-setup: provisioning incomplete; run the doctor target to see what is missing" >&2

# The proxy refuses GitHub source archives, so rebuild them into Bazel's
# repository cache once the pinned Bazel is installed. The `online`
# configuration above is already selected, and a failure is reported, never
# fatal: the session carries on without the archives it could not fetch.
export PATH="$HOME/.local/bin:$PATH"
run_target prefetch-cpp >&2 \
  || echo "online-session-setup: the prefetch-cpp target failed; the C++ targets that need a GitHub source archive will not build here; leave the tests to CI's gate and the sanitizers to its memory checks, and report them as not run (rerun it to see which repository it names)" >&2
exit 0
