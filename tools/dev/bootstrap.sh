#!/usr/bin/env bash
# Installs this repository's toolchain on a native Ubuntu or WSL host, then
# syncs the project's own dependencies.
#
# Idempotent: tools/dev/install-tools.sh skips every tool already at its pinned
# version, so rerunning this after a version bump upgrades only what moved. The
# versions come from containers/packages/toolchain.env -- never hardcode one here.
set -euo pipefail

script_source="$(readlink -f -- "${BASH_SOURCE[0]}")"
root="$(cd -- "$(dirname -- "$script_source")/../.." && pwd)"

log() { printf '\n==> %s\n' "$1"; }

if [[ "$(id -u)" -eq 0 ]]; then
  sudo() { "$@"; }
fi

log "System packages"
sudo apt-get update
sudo apt-get install --yes --no-install-recommends \
  ca-certificates curl git make python3 xz-utils

log "The C++ toolchain"
mapfile -t cpp_packages < <(grep -vE '^[[:space:]]*(#|$)' "$root/containers/packages/ubuntu-cpp.txt")
sudo apt-get install --yes --no-install-recommends "${cpp_packages[@]}"

log "Pinned tools into ~/.local/bin"
"$root/tools/dev/install-tools.sh" --prefix "$HOME/.local"
export PATH="$HOME/.local/bin:$PATH"

log "Project dependencies"
cd "$root"
# With make, or as the command .agents/project.toml maps the target to where
# the repository keeps no Makefile.
python3 -m tools.ci.targets run setup

# Report what actually landed on PATH rather than assuming the installs above
# took effect -- another tool manager can shadow ~/.local/bin.
log "Installed versions"
bash tools/dev/doctor.sh || true

if [[ -f Makefile ]]; then
  run="make"
else
  run="python3 -m tools.ci.targets run"
fi
cat <<DONE

Toolchain ready.

  $run help     every target
  $run check    the full gate, as CI runs it

If uv is not found in a new shell, add ~/.local/bin to PATH in your shell profile.
DONE
