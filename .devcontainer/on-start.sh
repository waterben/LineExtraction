#!/usr/bin/env bash
# Runs on every container start. Hooks the repository's shell profile into
# ~/.bashrc once, and only a block this script owns, marked by its first line.
set -euo pipefail

marker="# dev shell profile (managed by .devcontainer/on-start.sh)"
profile="/workspace/tools/dev/shell-profile.sh"
rc="$HOME/.bashrc"

touch "$rc"
if ! grep -qxF "$marker" "$rc"; then
  printf '\n%s\n[ -f %q ] && . %q\n' "$marker" "$profile" "$profile" >>"$rc"
fi
