#!/usr/bin/env bash
# Says whether one validation command can run in this session, without
# running it: exit 0 when it can, 77 -- and only then -- when it cannot,
# with the reason on stderr. The task loop asks before running a task's
# `Validate:` commands, so that an online session defers a check it cannot
# run, recording it as `Deferred:`, instead of stopping at it; a later run
# asks again before it discharges one. See docs/development/task-format.md.
#
#   check-available.sh '<command>'
#   check-available.sh --target <target> '<command>'
#
# A command cannot run when its program is not installed, or when it is
# `make` with a target whose requirement tools/dev/check-requirements.txt
# names and this session lacks: each of its commands must be on the PATH, or
# `docker`, a Docker daemon that answers. The command is split on
# whitespace and leading VAR=value words are skipped; nothing is executed.
#
# `--target` names the make target a mapped command stands for, in a
# repository whose `.github/ci.toml` sets `runner = "commands"`: the command
# is then the shell line `.agents/project.toml` maps the target to, which
# runs under bash, so only the target's requirements are checked, never the
# line's first word.
#
# CHECK_REQUIREMENTS overrides the requirements file, for the script's tests.
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")" && pwd)"
requirements="${CHECK_REQUIREMENTS:-$script_dir/check-requirements.txt}"
unavailable=77

usage() {
  echo "usage: $0 [--target <target>] '<command>'" >&2
  exit 2
}
target=""
if [[ $# -ge 1 && "$1" == --target ]]; then
  [[ $# -ge 2 && -n "$2" ]] || usage
  target="$2"
  shift 2
fi
[[ $# -eq 1 && -n "${1//[[:space:]]/}" ]] || usage
command_line="$1"

report_unavailable() {
  echo "unavailable: $command_line -- $1" >&2
  exit "$unavailable"
}

# The requirements a make target has, one per line, if the file names any.
requirements_of() {
  local target="$1" name requirement rest
  [[ -f "$requirements" ]] || return 0
  while read -r name rest; do
    [[ -z "$name" || "$name" == \#* ]] && continue
    if [[ "$name" == "$target" ]]; then
      for requirement in $rest; do
        printf '%s\n' "$requirement"
      done
      return 0
    fi
  done <"$requirements"
}

meets() {
  case "$1" in
    docker) command -v docker >/dev/null 2>&1 && docker info >/dev/null 2>&1 ;;
    *) command -v "$1" >/dev/null 2>&1 ;;
  esac
}

describe() {
  case "$1" in
    docker) echo "no Docker daemon answers in this session" ;;
    *) echo "$1 is not installed in this session" ;;
  esac
}

# Each requirement of one target, or the first one this session lacks.
check_target() {
  local requirement
  while read -r requirement; do
    [[ -z "$requirement" ]] && continue
    meets "$requirement" ||
      report_unavailable "$2 needs $requirement: $(describe "$requirement")"
  done < <(requirements_of "$1")
}

if [[ -n "$target" ]]; then
  check_target "$target" "$target"
  echo "available: $command_line"
  exit 0
fi

read -ra words <<<"$command_line"
index=0
while [[ $index -lt ${#words[@]} && "${words[$index]}" =~ ^[A-Za-z_][A-Za-z0-9_]*= ]]; do
  index=$((index + 1))
done
[[ $index -lt ${#words[@]} ]] || report_unavailable "it names no program"
program="${words[$index]}"
meets "$program" || report_unavailable "$(describe "$program")"

if [[ "$program" == make ]]; then
  for word in "${words[@]:$((index + 1))}"; do
    [[ "$word" == -* || "$word" == *=* ]] && continue
    check_target "$word" "make $word"
  done
fi
echo "available: $command_line"
