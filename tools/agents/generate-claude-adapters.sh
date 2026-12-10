#!/usr/bin/env bash
# Regenerates the harness adapters from .agents/skills/, the canonical
# multi-harness skill root, so a skill is defined exactly once and no adapter
# tree carries a second copy to drift:
#
#   .claude/skills/<name>/SKILL.md         every skill: its frontmatter,
#                                          verbatim but for the model lines
#                                          below, and a one-line pointer
#   .claude/commands/opsx/<short>.md       every skill whose frontmatter has
#   .github/prompts/opsx-<short>.prompt.md   `metadata.family: openspec`, as
#                                          the /opsx:<short> slash command and
#                                          the Copilot prompt of the same name
#
#   .claude/commands/<workflow>/<name>.md  every command a workflow in
#   .github/prompts/<workflow>-<name>.prompt.md  .agents/workflow.toml maps
#                                          to a skill, as /<workflow>:<name>
#                                          and its Copilot prompt
#
# <short> is the skill name without its `openspec-` prefix. A command or
# prompt carries a `description` (and a command the model lines below), the
# description taken verbatim from the
# skill's `metadata.short-description` when it has one and from its
# `description` otherwise: a slash-command picker shows one short line, which
# a skill's full description, written for model routing, rarely is.
#
# A skill whose frontmatter has `metadata.role` -- the step-model role it runs
# as, from .agents/models.toml -- also gets `model:` and `effort:` lines in its
# skill adapter and its command, the registry's default profile's choice for
# that role, read through tools/agents/step_models.py. Claude Code runs the
# rest of the turn that invokes the skill on that model, so a step runs on its
# recommended model without anyone switching. Only the Claude adapters carry
# them: the canonical frontmatter names the role, never a model, since a model
# is a fact the registry defines. --registry points at another registry.
#
# The generator also owns the three ANTHROPIC_DEFAULT_OPUS_MODEL,
# ANTHROPIC_DEFAULT_SONNET_MODEL and ANTHROPIC_DEFAULT_HAIKU_MODEL keys under
# `env` in .claude/settings.json, which pin an alias any of whose IDs the
# registry avoids to its first allowed ID, so Claude Code runs the alias on it in
# every skill, command and subagent. tools/agents/step_models.py settings
# writes them; under --check its stale keys are reported with the stale
# adapters. Nothing else in the file is touched. --settings points at another
# settings file. A fixture run, one given a directory flag, skips the settings
# unless --settings names one, so it never reads the real checkout's. The
# settings step also warns about a settings.local.json beside the file, or a
# user settings file, that sets one of those keys to another value; a warning
# is passed through and never changes the exit status.
#
# Sibling reference files stay in .agents/ and are never copied. That works
# because .agents/skills/<name>/ and .claude/skills/<name>/ sit at the same
# depth, so a link written as ../../../.agents/skills/<name>/<file> resolves to
# the same file from either tree. tools/agents/tests/skills_contract_test.sh
# enforces that form for every sibling link in a SKILL.md; a reference file,
# never copied, links relative to its own directory instead. See
# docs/development/agent-tooling.md.
#
# A command's body names its group and says it passes no `--workflow`, so the
# skill runs the repository's default tier; the skill, its
# description and its model lines are the skill's own, as above. Only
# files carrying that sentence are the generator's: it removes one whose
# command is gone, and leaves every other file under .claude/commands/ and
# .github/prompts/ alone.
#
# Runs against the real checkout by default; --agents-dir, --claude-dir,
# --commands-dir and --prompts-dir, all four together, point it at a fixture
# tree instead, which the contract tests do. There the workflow commands
# are generated only when --workflow-registry and --commands-root, the
# directory holding one directory per workflow, are given too. With --check it writes nothing: it generates into a
# scratch directory, compares that with the committed trees, and exits 1
# naming every adapter that is stale, missing or orphaned.
set -euo pipefail

script_source="$(readlink -f -- "${BASH_SOURCE[0]}")"
repository_root="$(cd -- "$(dirname -- "$script_source")/../.." && pwd)"

agents_dir="$repository_root/.agents/skills"
claude_dir="$repository_root/.claude/skills"
commands_dir="$repository_root/.claude/commands/opsx"
prompts_dir="$repository_root/.github/prompts"
registry="$repository_root/.agents/models.toml"
settings=""
workflow_registry=""
commands_root=""
check=0
given=()

# Whether the first argument equals one of the rest. A loop rather than
# `printf ... | grep -q`: grep exits at its first match, and a printf still
# writing then dies of SIGPIPE, which pipefail turns into a failed pipeline.
contains() {
  local needle="$1" item
  shift
  for item in "$@"; do
    [[ "$item" == "$needle" ]] && return 0
  done
  return 1
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --agents-dir | --claude-dir | --commands-dir | --prompts-dir)
      [[ $# -ge 2 ]] || {
        echo "$1 expects a directory" >&2
        exit 1
      }
      given+=("$1")
      case "$1" in
        --agents-dir) agents_dir="$2" ;;
        --claude-dir) claude_dir="$2" ;;
        --commands-dir) commands_dir="$2" ;;
        --prompts-dir) prompts_dir="$2" ;;
      esac
      shift 2
      ;;
    --registry)
      [[ $# -ge 2 ]] || {
        echo "$1 expects a file" >&2
        exit 1
      }
      registry="$2"
      shift 2
      ;;
    --settings)
      [[ $# -ge 2 && -n "$2" ]] || {
        echo "$1 expects a file" >&2
        exit 1
      }
      settings="$2"
      shift 2
      ;;
    --workflow-registry | --commands-root)
      [[ $# -ge 2 ]] || {
        echo "$1 expects a path" >&2
        exit 1
      }
      case "$1" in
        --workflow-registry) workflow_registry="$2" ;;
        --commands-root) commands_root="$2" ;;
      esac
      shift 2
      ;;
    --check)
      check=1
      shift
      ;;
    *)
      echo "Unknown argument: $1" >&2
      exit 1
      ;;
  esac
done

# Pointed at a fixture tree, the generator must not fall back to the real
# checkout for any output: a fixture's OpenSpec members would overwrite the
# committed commands, and its orphan sweep would delete them. So once any
# directory is given, all four are.
if [[ "${#given[@]}" -gt 0 ]]; then
  for option in --agents-dir --claude-dir --commands-dir --prompts-dir; do
    contains "$option" "${given[@]}" || {
      echo "$option is required once any of --agents-dir, --claude-dir, --commands-dir or --prompts-dir is given" >&2
      exit 1
    }
  done
fi

# The real checkout's project settings. A fixture tree gets none unless it
# names a settings file, so a fixture run never reads the checkout's own.
if [[ "${#given[@]}" -eq 0 && -z "$settings" ]]; then
  settings="$repository_root/.claude/settings.json"
fi

# The real checkout's workflow commands; a fixture names its own, or none.
if [[ "${#given[@]}" -eq 0 && -z "$workflow_registry" && -z "$commands_root" ]]; then
  workflow_registry="$repository_root/.agents/workflow.toml"
  commands_root="$repository_root/.claude/commands"
fi
if [[ -n "$workflow_registry" && -z "$commands_root" ]] ||
  [[ -z "$workflow_registry" && -n "$commands_root" ]]; then
  echo "--workflow-registry and --commands-root are given together" >&2
  exit 1
fi

[[ -d "$agents_dir" ]] || {
  echo "Not a directory: $agents_dir" >&2
  exit 1
}

# This script removes files and directories under each output directory,
# including a sweep over them for orphaned adapters. An empty directory
# argument satisfies `set -u` and would turn that sweep into a pass over the
# filesystem root, so validate before the first rm.
for output in "$claude_dir" "$commands_dir" "$prompts_dir"; do
  [[ -n "$output" ]] || {
    echo "An output directory must not be empty" >&2
    exit 1
  }
done

# The whole frontmatter block, verbatim, including any field beyond
# name/description (disable-model-invocation, paths, metadata, ...). The
# pointer adapter below must carry these through unchanged -- reconstructing
# only name/description would silently drop disable-model-invocation for a
# user-invoked skill, leaving its Claude Code mirror invocable by the model
# even though the canonical source is not.
frontmatter_block() {
  awk '
    /^---$/ { delim++; if (delim == 2) { print; exit } print; next }
    delim == 1 { print }
  ' "$1"
}

# A top-level frontmatter field's raw value, exactly as written (quotes
# included), or nothing.
frontmatter_field() {
  awk -v field="$1" '
    /^---$/ { delim++; if (delim == 2) exit; next }
    delim == 1 && index($0, field ":") == 1 {
      value = substr($0, length(field) + 2)
      sub(/^[ \t]+/, "", value)
      print value
      exit
    }
  ' "$2"
}

# A key's raw value inside the frontmatter's block-style `metadata:` map,
# or nothing.
metadata_field() {
  awk -v key="$1" '
    /^---$/ { delim++; if (delim == 2) exit; next }
    delim != 1 { next }
    /^metadata:[ \t]*$/ { in_metadata = 1; next }
    in_metadata && /^[ \t]+/ {
      line = $0
      sub(/^[ \t]+/, "", line)
      if (index(line, key ":") == 1) {
        value = substr(line, length(key) + 2)
        sub(/^[ \t]+/, "", value)
        print value
        exit
      }
      next
    }
    { in_metadata = 0 }
  ' "$2"
}

# The `model:` and `effort:` lines for a role, from the registry's default
# profile, or nothing for an empty role. A role the registry cannot resolve
# fails the run rather than writing an adapter without them.
role_lines() {
  local role="$1" skill="$2"
  [[ -n "$role" ]] || return 0
  [[ -f "$registry" ]] || {
    echo "$skill names metadata.role $role, but there is no registry at $registry" >&2
    exit 1
  }
  python3 -I "$repository_root/tools/agents/step_models.py" frontmatter \
    --registry "$registry" --harness claude --role "$role" || {
    echo "$skill names metadata.role $role, which $registry cannot resolve" >&2
    exit 1
  }
}

# settings_check: runs the settings step under --check. Its warning lines go
# straight to stderr and never count; every other line it prints is a finding,
# printed on stdout for the caller. A non-zero exit with no finding is a
# failure too, so a settings file the step cannot read still fails the check.
settings_check() {
  local output="" status=0 line findings_text=""
  output="$(python3 -I "$repository_root/tools/agents/step_models.py" settings \
    --settings "$settings" --registry "$registry" --check 2>&1)" || status=$?
  while IFS= read -r line; do
    [[ -n "$line" ]] || continue
    if [[ "$line" == "warning: "* ]]; then
      printf '%s\n' "$line" >&2
    else
      findings_text+="$line"$'\n'
    fi
  done <<<"$output"
  if [[ "$status" -ne 0 && -z "$findings_text" ]]; then
    findings_text="$settings: the settings check exited $status without a finding"$'\n'
  fi
  printf '%s' "$findings_text"
}

# The sentence every workflow command carries, which marks it as generated.
# The backticks are Markdown, not command substitution.
# shellcheck disable=SC2016
alias_marker='It passes no `--workflow`, so it runs the repository'"'"'s default tier.'

# One tab-separated line per workflow command: workflow, command, skill.
# tools/planning/workflow.py reads the registry, run from the repository
# root as a package, since it imports the settings module beside it.
workflow_commands() {
  python3 -I -c '
import sys
sys.path.insert(0, sys.argv[1])
from tools.planning.workflow import main
sys.exit(main(["commands", "--registry", sys.argv[2]]))
' "$repository_root" "$workflow_registry" || {
    echo "cannot list the commands in $workflow_registry" >&2
    exit 1
  }
}

# Workflow commands and prompts under <dir> that carry the workflow
# sentence, relative to <dir>, one per line: <dir>/*/*.md outside opsx/
# for commands, <dir>/*.prompt.md outside opsx-* for prompts.
marked_files() {
  local dir="$1" kind="$2" file relative
  [[ -d "$dir" ]] || return 0
  if [[ "$kind" == commands ]]; then
    for file in "$dir"/*/*.md; do
      [[ -e "$file" ]] || continue
      relative="${file#"$dir"/}"
      [[ "$relative" != opsx/* ]] || continue
      grep -Fq -- "$alias_marker" "$file" && printf '%s\n' "$relative"
    done
  else
    for file in "$dir"/*.prompt.md; do
      [[ -e "$file" ]] || continue
      relative="$(basename "$file")"
      [[ "$relative" != opsx-* ]] || continue
      grep -Fq -- "$alias_marker" "$file" && printf '%s\n' "$relative"
    done
  fi
  return 0
}

# compare_marked <generated> <committed> <kind> <label>: compare_tree for the
# workflow commands or prompts, which share their directory with files the
# generator does not own.
compare_marked() {
  local generated="$1" committed="$2" kind="$3" label="$4" relative
  {
    marked_files "$generated" "$kind"
    marked_files "$committed" "$kind"
  } | sort -u | while IFS= read -r relative; do
    if [[ ! -e "$committed/$relative" ]]; then
      echo "missing: $label/$relative"
    elif [[ ! -e "$generated/$relative" ]]; then
      echo "orphaned: $label/$relative"
    elif ! cmp -s -- "$generated/$relative" "$committed/$relative"; then
      echo "stale: $label/$relative"
    fi
  done
}

# Only ever remove a directory that is an adapter: one holding a SKILL.md.
remove_adapter_dir() {
  local dir="$1"
  [[ -e "$dir" ]] || return 0
  [[ -d "$dir" && -f "$dir/SKILL.md" ]] || {
    echo "Refusing to remove $dir: not a skill adapter directory (no SKILL.md)" >&2
    exit 1
  }
  rm -rf "$dir"
}

# Only ever remove a file that is a generated pointer: one naming the
# canonical skill root in the form `marker` gives.
remove_pointer_file() {
  local file="$1" marker="$2"
  [[ -e "$file" ]] || return 0
  if [[ ! -f "$file" ]] || ! grep -Fq -- "$marker" "$file"; then
    echo "Refusing to remove $file: not a generated adapter (no $marker pointer)" >&2
    exit 1
  fi
  rm -f "$file"
}

resolve_output() {
  mkdir -p "$1"
  local resolved
  resolved="$(cd -- "$1" && pwd)"
  [[ "$resolved" != "/" ]] || {
    echo "Refusing to generate adapters into the filesystem root" >&2
    exit 1
  }
  printf '%s\n' "$resolved"
}

# generate <claude_dir> <commands_dir> <prompts_dir>: writes every adapter and
# removes every orphan. The commands and prompts directories are created only
# when the family has a member, and the commands directory, which holds
# nothing else, is removed again once it is empty.
generate() {
  local out_skills="$1" out_commands="$2" out_prompts="$3" out_aliases="${4:-}"
  local skill_dir name skill_md subject short description family role lines
  local members=()

  out_skills="$(resolve_output "$out_skills")"

  for skill_dir in "$agents_dir"/*/; do
    [[ -d "$skill_dir" ]] || continue
    name="$(basename "$skill_dir")"
    skill_md="$skill_dir/SKILL.md"
    [[ -f "$skill_md" ]] || continue

    # The subject is the skill's own name, read as words.
    subject="${name//-/ }"

    # One pointer adapter per skill, whatever the file count. A skill's own
    # reference files are not copied: they stay in .agents/, and the
    # canonical SKILL.md links to them with a ../../../.agents/skills/...
    # path that resolves identically from either tree.
    role="$(metadata_field role "$skill_md")"
    lines="$(role_lines "$role" "$name")"
    remove_adapter_dir "$out_skills/$name"
    mkdir -p "$out_skills/$name"
    {
      # The frontmatter, with the role's lines before its closing delimiter;
      # a skill without a role keeps its block exactly as written.
      if [[ -n "$lines" ]]; then
        frontmatter_block "$skill_md" | sed '$d'
        printf '%s\n' "$lines"
        echo "---"
      else
        frontmatter_block "$skill_md"
      fi
      echo
      echo "Follow the attached canonical $subject skill:"
      echo
      echo "@../../../.agents/skills/$name/SKILL.md"
    } >"$out_skills/$name/SKILL.md"

    family="$(metadata_field family "$skill_md")"
    if [[ "$family" == "openspec" ]]; then
      members+=("$name")
    fi
  done

  # Remove an adapter whose source skill no longer exists, so a deleted skill
  # does not keep answering in Claude Code.
  local adapter_dir
  for adapter_dir in "$out_skills"/*/; do
    [[ -d "$adapter_dir" ]] || continue
    name="$(basename "$adapter_dir")"
    [[ -d "$agents_dir/$name" ]] || remove_adapter_dir "${adapter_dir%/}"
  done

  local shorts=()
  if [[ "${#members[@]}" -gt 0 ]]; then
    out_commands="$(resolve_output "$out_commands")"
    out_prompts="$(resolve_output "$out_prompts")"
    for name in "${members[@]}"; do
      skill_md="$agents_dir/$name/SKILL.md"
      short="${name#openspec-}"
      [[ "$short" != "$name" && -n "$short" ]] || {
        echo "$name carries metadata.family: openspec but is not named openspec-<short>" >&2
        exit 1
      }
      shorts+=("$short")
      description="$(metadata_field short-description "$skill_md")"
      [[ -n "$description" ]] || description="$(frontmatter_field description "$skill_md")"
      case "$description" in
        "" | ">"* | "|"*)
          echo "$name has no one-line description for its command; add metadata.short-description" >&2
          exit 1
          ;;
      esac
      lines="$(role_lines "$(metadata_field role "$skill_md")" "$name")"
      {
        printf -- '---\ndescription: %s\n' "$description"
        [[ -z "$lines" ]] || printf '%s\n' "$lines"
        printf -- '---\n\nFollow the attached canonical OpenSpec skill:\n\n@../../../.agents/skills/%s/SKILL.md\n' "$name"
      } >"$out_commands/$short.md"
      printf -- '---\ndescription: %s\n---\n\nFollow the canonical\n[OpenSpec %s skill](../../.agents/skills/%s/SKILL.md).\n' \
        "$description" "$short" "$name" >"$out_prompts/opsx-$short.prompt.md"
    done
  fi

  # A workflow's commands, from the registry's own listing.
  local flow command skill body file
  local alias_files=() alias_prompts=() swept=() listing=""
  if [[ -n "$out_aliases" && -f "$workflow_registry" ]]; then
    # Listed first, so an unreadable registry stops the run before the
    # sweep below would take every command for an orphan.
    listing="$(workflow_commands)" || exit 1
  fi
  if [[ -n "$listing" ]]; then
    while IFS=$'\t' read -r flow command skill; do
      [[ -n "$flow" ]] || continue
      skill_md="$agents_dir/$skill/SKILL.md"
      [[ -f "$skill_md" ]] || {
        echo "workflow $flow: command $command names $skill, which has no SKILL.md under $agents_dir" >&2
        exit 1
      }
      description="$(metadata_field short-description "$skill_md")"
      [[ -n "$description" ]] || description="$(frontmatter_field description "$skill_md")"
      case "$description" in
        "" | ">"* | "|"*)
          echo "$skill has no one-line description for its command; add metadata.short-description" >&2
          exit 1
          ;;
      esac
      lines="$(role_lines "$(metadata_field role "$skill_md")" "$skill")"
      out_aliases="$(resolve_output "$out_aliases")"
      out_prompts="$(resolve_output "$out_prompts")"
      mkdir -p "$out_aliases/$flow"
      body="$alias_marker"
      {
        printf -- '---\ndescription: %s\n' "$description"
        [[ -z "$lines" ]] || printf '%s\n' "$lines"
        # shellcheck disable=SC2016 # Markdown backticks, printed as written.
        printf -- '---\n\nThis is `/%s:%s`, of the `%s` command group. %s\n\nFollow the attached canonical skill:\n\n@../../../.agents/skills/%s/SKILL.md\n' \
          "$flow" "$command" "$flow" "$body" "$skill"
      } >"$out_aliases/$flow/$command.md"
      # shellcheck disable=SC2016 # Markdown backticks, printed as written.
      printf -- '---\ndescription: %s\n---\n\nThis is `/%s-%s`, of the `%s` command group. %s\n\nFollow the canonical\n[%s skill](../../.agents/skills/%s/SKILL.md).\n' \
        "$description" "$flow" "$command" "$flow" "$body" "$skill" "$skill" \
        >"$out_prompts/$flow-$command.prompt.md"
      alias_files+=("$flow/$command.md")
      alias_prompts+=("$flow-$command.prompt.md")
    done <<<"$listing"
  fi

  # Remove a workflow command or prompt whose command is gone: only a file
  # carrying the workflow sentence is ours, and never one under opsx/.
  if [[ -n "$out_aliases" && -d "$out_aliases" ]]; then
    for file in "$out_aliases"/*/*.md; do
      [[ -e "$file" ]] || continue
      short="${file#"$out_aliases"/}"
      [[ "$short" != opsx/* ]] || continue
      grep -Fq -- "$alias_marker" "$file" || continue
      ! contains "$short" "${alias_files[@]}" || continue
      rm -f "$file"
      swept+=("$(dirname "$file")")
    done
    # Only a folder this sweep emptied goes, never a person's own.
    for file in "${swept[@]}"; do
      rmdir -- "$file" 2>/dev/null || true
    done
  fi
  if [[ -n "$out_aliases" && -d "$out_prompts" ]]; then
    for file in "$out_prompts"/*.prompt.md; do
      [[ -e "$file" ]] || continue
      short="$(basename "$file")"
      [[ "$short" != opsx-* ]] || continue
      grep -Fq -- "$alias_marker" "$file" || continue
      contains "$short" "${alias_prompts[@]}" || rm -f "$file"
    done
  fi

  # Remove a command or prompt whose source skill left the family. The
  # prompts directory holds other prompts too; only opsx-* ones are ours.
  local file
  if [[ -d "$out_commands" ]]; then
    for file in "$out_commands"/*.md; do
      [[ -e "$file" ]] || continue
      short="$(basename "$file" .md)"
      contains "$short" "${shorts[@]}" ||
        remove_pointer_file "$file" "@../../../.agents/skills/"
    done
    rmdir -- "$out_commands" 2>/dev/null || true
  fi
  if [[ -d "$out_prompts" ]]; then
    for file in "$out_prompts"/opsx-*.prompt.md; do
      [[ -e "$file" ]] || continue
      short="$(basename "$file" .prompt.md)"
      short="${short#opsx-}"
      contains "$short" "${shorts[@]}" ||
        remove_pointer_file "$file" "](../../.agents/skills/"
    done
  fi
}

# compare_tree <generated> <committed> <glob> <label>: prints one line per
# file matching <glob> that differs, is missing, or is left over. A missing
# directory reads as an empty one.
compare_tree() {
  local generated="$1" committed="$2" pattern="$3" label="$4" relative
  # `if`, not `&&`: a missing last directory would otherwise end the block
  # with a failing status, which pipefail turns into a silent exit 1.
  {
    if [[ -d "$generated" ]]; then
      (cd -- "$generated" && find . ! -type d -path "./$pattern" -print)
    fi
    if [[ -d "$committed" ]]; then
      (cd -- "$committed" && find . ! -type d -path "./$pattern" -print)
    fi
  } | sed 's#^\./##' | sort -u | while IFS= read -r relative; do
    if [[ ! -e "$committed/$relative" ]]; then
      echo "missing: $label/$relative"
    elif [[ ! -e "$generated/$relative" ]]; then
      echo "orphaned: $label/$relative"
    elif ! cmp -s -- "$generated/$relative" "$committed/$relative"; then
      echo "stale: $label/$relative"
    fi
  done
}

if [[ "$check" -eq 1 ]]; then
  scratch="$(mktemp -d)"
  trap 'rm -rf "$scratch"' EXIT
  generate "$scratch/skills" "$scratch/commands" "$scratch/prompts" \
    "${commands_root:+$scratch/aliases}"
  findings="$(
    compare_tree "$scratch/skills" "$claude_dir" "*" "$claude_dir"
    compare_tree "$scratch/commands" "$commands_dir" "*" "$commands_dir"
    compare_tree "$scratch/prompts" "$prompts_dir" "opsx-*.prompt.md" "$prompts_dir"
    if [[ -n "$commands_root" ]]; then
      compare_marked "$scratch/aliases" "$commands_root" commands "$commands_root"
      compare_marked "$scratch/prompts" "$prompts_dir" prompts "$prompts_dir"
    fi
    if [[ -n "$settings" ]]; then
      settings_check
    fi
  )"
  if [[ -n "$findings" ]]; then
    printf '%s\n' "$findings" >&2
    echo "The committed adapters differ from what $(basename "$0") generates; run make agents." >&2
    exit 1
  fi
  echo "The committed adapters match .agents/skills."
  exit 0
fi

generate "$claude_dir" "$commands_dir" "$prompts_dir" "$commands_root"
if [[ -n "$settings" ]]; then
  python3 -I "$repository_root/tools/agents/step_models.py" settings \
    --settings "$settings" --registry "$registry" || {
    echo "$settings could not be pinned; the message above says why" >&2
    exit 1
  }
fi
echo "Generated the adapters for $agents_dir."
