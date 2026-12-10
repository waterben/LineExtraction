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

# The C++ packages the list names, installed where dpkg-query reports them
# missing: `make typecheck-cpp` needs clang-tidy, and the other C++ targets need
# the rest. Read as bootstrap.sh reads the list. A failed install is reported,
# never fatal, like the blocks around it.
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
  } >&2 || echo "online-session-setup: installing ${missing_packages[*]} from containers/packages/ubuntu-cpp.txt failed; without them 'make typecheck-cpp' (clang-tidy) and the other C++ targets will not run here, so report them as not run" >&2
fi

{
  "$root/tools/dev/install-tools.sh" --prefix "$HOME/.local" \
    && export PATH="$HOME/.local/bin:$PATH" \
    && make -C "$root" setup-deps
} >&2 || echo "online-session-setup: provisioning incomplete; run 'make doctor' to see what is missing" >&2

# The proxy refuses GitHub source archives, so rebuild them into Bazel's
# repository cache once the pinned Bazel is installed. The `online`
# configuration above is already selected, and a failure is reported, never
# fatal: the session carries on without the archives it could not fetch.
export PATH="$HOME/.local/bin:$PATH"
make -C "$root" prefetch-cpp >&2 \
  || echo "online-session-setup: 'make prefetch-cpp' failed; the C++ targets that need a GitHub source archive will not build here; leave the tests to CI's gate, the sanitizers run nowhere else, so report them as not run (rerun it to see which repository it names)" >&2
exit 0
