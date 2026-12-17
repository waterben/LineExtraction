#!/usr/bin/env bash
# The OpenSpec skill family's own contract: which .agents/skills/openspec-*
# directories are members, that each has both short names in pointer form,
# that the invocation policy (openspec_skills.tsv) matches what each member
# actually declares, and that no member's text uses harness-specific syntax
# or a forbidden command. check_family() prints one line per violation it
# finds in a fixture root (agents-skills/, claude-commands-opsx/,
# github-prompts/, openspec_skills.tsv); a "bad-*" fixture under
# tools/agents/tests/fixture/openspec-skills/ proves exactly one rule, and
# good/ proves the checker accepts a compliant family. The real
# .agents/skills/, .claude/commands/opsx/, .github/prompts/ and
# tools/agents/tests/openspec_skills.tsv are then checked the same way, and
# member-specific phrases (case 6) are checked separately, by name.
set -euo pipefail

# Runs standalone (make agents-check) as well as under a test runner that
# sets TEST_SRCDIR/TEST_WORKSPACE.
if [[ -n "${TEST_SRCDIR:-}" && -n "${TEST_WORKSPACE:-}" ]]; then
  root="$TEST_SRCDIR/$TEST_WORKSPACE"
else
  script_source="$(readlink -f -- "${BASH_SOURCE[0]}")"
  root="$(cd -- "$(dirname -- "$script_source")/../../.." && pwd)"
fi
fixture_root="$root/tools/agents/tests/fixture/openspec-skills"

fail() {
  echo "FAIL: $1" >&2
  exit 1
}

frontmatter_block() {
  awk '
    /^---$/ { delim++; next }
    delim == 1 { print }
    delim >= 2 { exit }
  ' "$1" 2>/dev/null || true
}

# Whether the first argument equals one of the rest. grep -q in a pipeline
# exits at its first match and can leave the writer to die of SIGPIPE, which
# pipefail reports as a failed pipeline, so neither this nor the marker test
# below pipes into it.
contains() {
  local needle="$1" item
  shift
  for item in "$@"; do
    [[ "$item" == "$needle" ]] && return 0
  done
  return 1
}

has_family_marker() {
  grep -Fq 'family: openspec' <<<"$(frontmatter_block "$1/SKILL.md")"
}

# check_family <agents_dir> <commands_dir> <prompts_dir> <tsv>: prints one
# "FAIL: ..." line per violation, nothing if the family it describes is
# fully compliant.
check_family() {
  local agents_dir="$1" commands_dir="$2" prompts_dir="$3" tsv="$4"
  local dir name short invocation line

  declare -A tsv_short tsv_invocation
  local tsv_names=()
  if [[ -f "$tsv" ]]; then
    while IFS=$'\t' read -r name short invocation; do
      [[ -n "$name" ]] || continue
      tsv_names+=("$name")
      tsv_short["$name"]="$short"
      tsv_invocation["$name"]="$invocation"
    done <"$tsv"
  fi

  local all_openspec_dirs=() marked_members=()
  if [[ -d "$agents_dir" ]]; then
    for dir in "$agents_dir"/openspec-*/; do
      [[ -d "$dir" ]] || continue
      name="$(basename "$dir")"
      all_openspec_dirs+=("$name")
      if has_family_marker "$dir"; then
        marked_members+=("$name")
      fi
    done
  fi

  # --- 1: marked members equal the tsv's names, in both directions.
  for name in "${marked_members[@]}"; do
    contains "$name" "${tsv_names[@]}" ||
      echo "FAIL: $name carries the openspec family marker but is not listed in $tsv"
  done
  for name in "${tsv_names[@]}"; do
    contains "$name" "${marked_members[@]}" ||
      echo "FAIL: $tsv lists $name, which is not a marked member under $agents_dir"
  done

  # --- 2: every openspec-* directory is a member -- an unmarked one is
  # what a generator overwrite looks like.
  for name in "${all_openspec_dirs[@]}"; do
    contains "$name" "${marked_members[@]}" ||
      echo "FAIL: $agents_dir/$name starts with openspec- but carries no family marker"
  done

  # --- 3: every member has both short names, in pointer form; nothing
  # unlisted uses the opsx paths.
  local listed_shorts=()
  for name in "${tsv_names[@]}"; do
    contains "$name" "${marked_members[@]}" || continue
    short="${tsv_short[$name]}"
    listed_shorts+=("$short")
    local command_file="$commands_dir/$short.md"
    local prompt_file="$prompts_dir/opsx-$short.prompt.md"
    if [[ -f "$command_file" ]]; then
      grep -Fq "@../../../.agents/skills/$name/SKILL.md" "$command_file" ||
        echo "FAIL: $command_file does not point at $name/SKILL.md"
    else
      echo "FAIL: missing $command_file for member $name"
    fi
    if [[ -f "$prompt_file" ]]; then
      grep -Fq "$name/SKILL.md" "$prompt_file" ||
        echo "FAIL: $prompt_file does not point at $name/SKILL.md"
    else
      echo "FAIL: missing $prompt_file for member $name"
    fi
  done
  if [[ -d "$commands_dir" ]]; then
    for dir in "$commands_dir"/*.md; do
      [[ -f "$dir" ]] || continue
      short="$(basename "$dir" .md)"
      contains "$short" "${listed_shorts[@]}" ||
        echo "FAIL: $dir names a short form not listed in $tsv"
    done
  fi
  if [[ -d "$prompts_dir" ]]; then
    for dir in "$prompts_dir"/opsx-*.prompt.md; do
      [[ -f "$dir" ]] || continue
      short="$(basename "$dir" .prompt.md)"
      short="${short#opsx-}"
      contains "$short" "${listed_shorts[@]}" ||
        echo "FAIL: $dir names a short form not listed in $tsv"
    done
  fi

  # --- 4: disable-model-invocation: true is present exactly on user
  # members.
  for name in "${tsv_names[@]}"; do
    contains "$name" "${marked_members[@]}" || continue
    invocation="${tsv_invocation[$name]}"
    local carries_flag=0
    if grep -Fq 'disable-model-invocation: true' "$agents_dir/$name/SKILL.md"; then
      carries_flag=1
    fi
    if [[ "$invocation" == "user" && "$carries_flag" -eq 0 ]]; then
      echo "FAIL: $name is listed as user-invoked but carries no disable-model-invocation: true"
    elif [[ "$invocation" == "auto" && "$carries_flag" -eq 1 ]]; then
      echo "FAIL: $name is listed as auto but carries disable-model-invocation: true"
    fi
  done

  # --- 5: harness-neutral text; no forbidden command.
  # shellcheck disable=SC2016 # these are literal spans to search for, not expansions
  local forbidden=(
    '$ARGUMENTS' '${CLAUDE_' 'AskUserQuestion' 'TodoWrite'
    'openspec init' 'openspec update' 'git push' 'git rebase'
    '--amend' '--force' 'gh pr'
  )
  for name in "${marked_members[@]}"; do
    for line in "${forbidden[@]}"; do
      if grep -Fq -- "$line" "$agents_dir/$name/SKILL.md" 2>/dev/null; then
        echo "FAIL: $name/SKILL.md names the forbidden text: $line"
      fi
    done
  done

  return 0
}

# Each fixture proves exactly one rule; run in a subshell so a real
# assertion failure here never escapes as a false pass.
assert_fixture_fails() {
  local case_name="$1" keyword="$2"
  local fdir="$fixture_root/$case_name"
  [[ -d "$fdir" ]] || fail "missing fixture tools/agents/tests/fixture/openspec-skills/$case_name"
  local output
  output="$(check_family "$fdir/agents-skills" "$fdir/claude-commands-opsx" "$fdir/github-prompts" "$fdir/openspec_skills.tsv")"
  [[ -n "$output" ]] || fail "fixture $case_name produced no violation; the checker did not catch it"
  grep -Fq -- "$keyword" <<<"$output" ||
    fail "fixture $case_name's violation did not mention '$keyword': $output"
}

assert_fixture_fails "bad-unlisted-member" "carries no family marker"
assert_fixture_fails "bad-missing-short-name" "missing $fixture_root/bad-missing-short-name/claude-commands-opsx/fixture.md"
assert_fixture_fails "bad-invocation-mismatch" "is listed as user-invoked but carries no disable-model-invocation"
assert_fixture_fails "bad-forbidden-text" "forbidden text: git push"

good_output="$(check_family "$fixture_root/good/agents-skills" "$fixture_root/good/claude-commands-opsx" "$fixture_root/good/github-prompts" "$fixture_root/good/openspec_skills.tsv")"
[[ -z "$good_output" ]] || fail "the compliant fixture produced a violation: $good_output"

# The compliant fixture's command and prompt are exactly what the generator
# writes for its member, so the form this test accepts is the form
# tools/agents/generate-claude-adapters.sh produces.
generated="$(mktemp -d)"
trap 'rm -rf "$generated"' EXIT
bash "$root/tools/agents/generate-claude-adapters.sh" \
  --agents-dir "$fixture_root/good/agents-skills" --claude-dir "$generated/skills" \
  --commands-dir "$generated/commands" --prompts-dir "$generated/prompts" >/dev/null ||
  fail "the generator failed on the compliant fixture"
diff -r "$generated/commands" "$fixture_root/good/claude-commands-opsx" >/dev/null ||
  fail "the compliant fixture's command is not what the generator writes"
diff -r "$generated/prompts" "$fixture_root/good/github-prompts" >/dev/null ||
  fail "the compliant fixture's prompt is not what the generator writes"

# The real tree, held to the same contract.
real_output="$(check_family "$root/.agents/skills" "$root/.claude/commands/opsx" "$root/.github/prompts" "$root/tools/agents/tests/openspec_skills.tsv")"
[[ -z "$real_output" ]] || fail "the real OpenSpec skill family has a violation: $real_output"

# --- 6: member-specific phrases, checked by name against the real tree.
# Flatten a file before matching a phrase against it: prose wraps at the
# column width, so a phrase of more than a few words can legitimately fall
# across a line break. Collapsing runs of whitespace means an asserted
# phrase carries single spaces between its words. Matching line by line
# reported such a phrase missing although the skill said it, and --
# the half that hid a defect -- reported a forbidden phrase absent
# although the skill said it.
flatten() { tr '\n' ' ' | tr -s ' '; }
# The text between a file's openspec markers. A render strips the markers and
# keeps the block's text, and this script ships only with the openspec module,
# so a file without its markers is read whole.
openspec_block() {
  if grep -Fq -- '<!-- module:begin openspec -->' "$1"; then
    awk '/<!-- module:begin openspec -->/ { on = 1; next }
      /<!-- module:end openspec -->/ { on = 0 }
      on' "$1"
  else
    cat "$1"
  fi
}
check_member_phrase() {
  local name="$1" phrase="$2"
  local skill="$root/.agents/skills/$name/SKILL.md"
  [[ -f "$skill" ]] || return 0 # not built yet; case 1 above already flags this
  grep -Fq -- "$phrase" <<<"$(flatten <"$skill")" ||
    fail "$name/SKILL.md does not name: $phrase"
}
check_member_phrase_absent() {
  local name="$1" phrase="$2"
  local skill="$root/.agents/skills/$name/SKILL.md"
  [[ -f "$skill" ]] || return 0
  if grep -Fq -- "$phrase" <<<"$(flatten <"$skill")"; then
    fail "$name/SKILL.md names $phrase, which it must not"
  fi
}

check_member_phrase_absent "openspec-explore" "openspec new"
check_member_phrase "openspec-propose" "openspec new change"
# A plain request for a proposal reaches write-proposal; propose plans only
# on request, takes that proposal as its input and moves it into the change.
check_member_phrase "openspec-explore" "write-proposal"
check_member_phrase "openspec-propose" "write-proposal"
check_member_phrase "openspec-propose" "docs/planning/"
check_member_phrase "openspec-propose" "as \`planning.md\`"
check_member_phrase "openspec-ship" "planning.md"
check_member_phrase "openspec-propose" "openspec instructions"
check_member_phrase "openspec-propose" "openspec validate"
check_member_phrase "openspec-propose" "docs/development/task-format.md"
check_member_phrase "openspec-update" "openspec validate"
check_member_phrase "openspec-update" "docs/development/task-format.md"
check_member_phrase "openspec-update" "Revisions"
check_member_phrase "openspec-apply" "task-loop.md"
check_member_phrase "openspec-apply" "openspec validate"
check_member_phrase_absent "openspec-apply" "1. **Red"
check_member_phrase "openspec-verify" "CRITICAL"
check_member_phrase "openspec-verify" "openspec validate"
check_member_phrase "openspec-verify" "review.md"
check_member_phrase "openspec-archive" "openspec archive"
check_member_phrase "openspec-archive" "HEAD"
check_member_phrase "openspec-archive" "no CRITICAL"
check_member_phrase "openspec-archive" "ticked"

# The schemas and the task format check: propose picks the schema and says
# why, writes a strict change's work packages, and every skill that reads
# tasks.md runs the check instead of reading the format by eye.
check_member_phrase "openspec-propose" "make task-format-check"
check_member_phrase "openspec-propose" "\`lean\` unless"
check_member_phrase "openspec-propose" "proof of concept, which gets \`poc\`"
check_member_phrase "openspec-propose" "re-baselines a golden"
check_member_phrase "openspec-propose" "another recorded contract"
check_member_phrase "openspec-propose" "a parser or writer for a recorded data format"
check_member_phrase "openspec-propose" "moves a component boundary"
check_member_phrase "openspec-propose" "in one line"
check_member_phrase "openspec-propose" "workpackages/"
check_member_phrase "openspec-propose" "## Decisions"
check_member_phrase "openspec-propose" "docs/adr/"
check_member_phrase_absent "openspec-propose" "no automated task-format check"
check_member_phrase "openspec-update" "make task-format-check"
check_member_phrase "openspec-update" "to its work package"
check_member_phrase "openspec-apply" "make task-format-check"
check_member_phrase "openspec-verify" "make task-format-check"
check_member_phrase "openspec-verify" "one that is neither is CRITICAL"
check_member_phrase "openspec-verify" "on \`strict\` from its work-package block"
check_member_phrase_absent "openspec-propose" "proposal, specs, design and tasks"
check_member_phrase "openspec-verify" "Covers:"

# The task loop and its reviewer brief read a strict change's work package.
check_reference_phrase() {
  local file="$1" phrase="$2"
  local reference="$root/.agents/skills/change-workflow/references/$file"
  grep -Fq -- "$phrase" <<<"$(flatten <"$reference")" ||
    fail "change-workflow/references/$file does not name: $phrase"
}
# The reviewer reads a scope's staged diff on top of its base commit, a wave's
# work package in its worktree before its merge, so no merge range remains.
check_reference_phrase task-review.md "\`git diff --cached <base sha>\`"
check_reference_phrase task-review.md "\`<base sha>..\`"
check_reference_phrase task-review.md "\`git diff <base sha>..HEAD\`"
check_reference_phrase task-review.md "in its worktree before its merge"
check_reference_phrase task-review.md "counts committed changes only"
check_reference_phrase task-review.md "the commit that adds the section is the reviewed work with its fixes"
check_reference_phrase task-review.md "serial \`per-task\` or \`per-wp\` scope, the commit that adds the section"
check_reference_phrase task-review.md "the section rides the fix-pass commit"
check_reference_phrase task-review.md "its fixes and section make one later commit"
check_reference_phrase task-review.md "the merge base for the first review"
check_reference_phrase task-review.md "the change branch's \`HEAD\` when it resumed"
check_reference_phrase task-review.md "the reason for each staged path outside"
check_reference_phrase task-review.md "inside the scope just reviewed"
check_reference_phrase task-loop.md "the reason for each staged path outside"
check_reference_phrase task-loop.md "reviewed first, as a scope of their own"
for stale in "the task just reviewed" "the reviewed commit changed" "no reason given in the commit body" "each given every task"; do
  if grep -Fq -- "$stale" <<<"$(flatten <"$root/.agents/skills/change-workflow/references/task-review.md")"; then
    fail "task-review.md still names: $stale"
  fi
done
for stale in "has no plain range" "<merge>^1..<merge>" "first-parent"; do
  if grep -Fq -- "$stale" <<<"$(flatten <"$root/.agents/skills/change-workflow/references/task-review.md")"; then
    fail "task-review.md still names: $stale"
  fi
done
# Verify reads the decision log itself rather than leaving it to the archive.
check_member_phrase "openspec-verify" "tools.planning.decisions open"
check_member_phrase "openspec-verify" "is a WARNING naming it"
check_member_phrase "openspec-verify" "which is CRITICAL"
check_member_phrase "openspec-verify" "openspec-walkthrough"
check_reference_phrase task-loop.md "reads them from its work-package block"
check_reference_phrase task-loop.md "\`workpackages/WP-NNN-*.md\`"
check_reference_phrase task-loop.md "Acceptance criteria and Definition of done"
check_reference_phrase task-loop.md "an \`Outcome:\` note"
check_reference_phrase task-review.md "the change's work-package file"

# The testing mode, grants and the refine gate: under test-after the test
# comes after the change and the reviewer checks it would fail without it;
# a granted hard stop is handled as a decide finding; apply runs the gate.
check_reference_phrase task-loop.md "Under \`testing: test-after\` there is no red step"
check_reference_phrase task-loop.md "A change's \`grants:\` line"
check_reference_phrase task-loop.md "handles it as a \`decide\` finding at its level"
check_reference_phrase task-review.md "test-after"
check_reference_phrase task-review.md "would fail without the change"
check_member_phrase "openspec-apply" "tools.planning.refine gate"
check_member_phrase "openspec-apply" "--testing"
check_member_phrase "openspec-apply" "--session-refine"
check_member_phrase "openspec-ship" "openspec-refine"

# Refine records the change's readiness and its verdict; grilling asks one
# question at a time, records answers, and hands over to refine.
for phrase in "refine.md" "Verdict:" "check-available.sh" "grants:" "WP-000" \
  "\`accepted\` entry" "tools.planning.refine check"; do
  check_member_phrase "openspec-refine" "$phrase"
done
for phrase in "one question at a time" "recommended answer" "\`accepted\` entry" \
  "openspec-refine"; do
  check_member_phrase "openspec-grill" "$phrase"
done
check_member_phrase "openspec-propose" "openspec-refine"

# Refine asks about grants only where the resolver printed the source none;
# where the change or its workflow sets them it states them with their source
# and writes no grants: line of its own, and the report names them.
check_member_phrase "openspec-refine" "source is \`none\`"
check_member_phrase "openspec-refine" "state the grants with their source in one line"
check_member_phrase "openspec-refine" "write no \`grants:\` line of its own"
check_member_phrase "openspec-refine" "a \`grants:\` line only on the person's ask"
check_member_phrase "openspec-refine" "the grants and their source, the testing mode"

# The task loop, change-workflow and apply speak of the change's resolved
# grants -- its grants: line, else its workflow's. Apply states them with their
# source before the first task wherever the list is not empty or the source is
# not none.
check_reference_phrase task-loop.md "else its workflow's \`grants\`, names the classes of the stops above"
check_reference_phrase task-loop.md "\`tools.planning.change_settings resolve\` prints them with their source"
check_member_phrase "change-workflow" "unless the change's resolved grants -- its \`grants:\` line, else its workflow's -- accepted its class in advance"
check_member_phrase "openspec-apply" "the grants (the change's \`grants:\` line, else its workflow's)"
check_member_phrase "openspec-apply" "wherever the list is not empty or its source is not \`none\`"

# The task loop declares the one standing answer `run.scope-overflow`: from
# `unattended` up, work beyond the change's promise is narrowed, backlogged and
# recorded as a decision instead of stopping the run. Below `unattended`
# and under `ask` it stops as before, and it touches no ticked task, widens no
# scope and answers no other scope, architecture or compatibility decision.
# shellcheck disable=SC2016 # backticks are literal Markdown code spans in the phrases
for phrase in \
  "(standing-answers.md)" \
  "\`run.scope-overflow\`" \
  "\`narrow-and-backlog\`" \
  "\`ask\`, the default: stop, as the hard stop above says" \
  "applies from \`unattended\` up, \`full-unattended\` included, and only to work beyond the change's promise" \
  "\`supervised\`, \`task\` and \`workpackage\` resolve the key with \`--session=ask\`" \
  "through \`openspec-update\`'s rules" \
  "\`docs/internal/backlog.md\`" \
  "an \`open\` entry in \`decisions.md\` whose \`Why:\` names the standing answer" \
  "prints the record line and carries on" \
  "touches no ticked task" \
  "never widens the change's scope" \
  "no other scope, architecture or compatibility decision" \
  "work that is not beyond the promise stays a hard stop"; do
  check_reference_phrase task-loop.md "$phrase"
done
check_reference_phrase task-loop.md "is answered, from \`unattended\` up, by the standing answer \`run.scope-overflow\`"
check_reference_phrase task-loop.md "the tasks text of any unticked task, the one in progress included"
check_reference_phrase task-loop.md "In a wave, the narrowing and the backlog item are written on the change branch alone"
check_reference_phrase task-loop.md "never revises the tasks of a work package running in the same wave"
check_reference_phrase task-loop.md "the narrowing and the backlog item are committed with their decision entry before any stash"
# A run records its own decision as `open`, or `defaulted` where the change's
# `decisions:` line says so -- a decision or a cut -- and never writes
# `accepted`, which means a person agreed. A granted stop and a scope overflow
# stay `open` whatever the setting, as the preferences spec says.
# The resolver prints the setting beside the others.
# shellcheck disable=SC2016 # backticks are literal Markdown code spans in the phrases
for phrase in \
  "the change's grants, its decisions setting and the workflow" \
  "\`## D-NNN -- <date> -- <scope> -- <status>\`" \
  "The status is \`open\`, or \`defaulted\` where the change's resolved \`decisions\` setting is \`defaulted\`" \
  "set by its \`decisions:\` line alone, else \`open\`" \
  "with the same \`What:\` and \`Why:\` either way" \
  "A run never writes \`accepted\`: that status means a person agreed" \
  "A \`defaulted\` entry does not block the archive" \
  "recording an \`open\` entry whose \`Why:\` names the grant, \`open\` whatever the \`decisions\` setting" \
  "as [Deciding under unattended](#deciding-under-unattended) numbers it, \`open\` whatever the \`decisions\` setting" \
  "A granted stop and a scope overflow are the exceptions"; do
  check_reference_phrase task-loop.md "$phrase"
done
# The cut decision's form is the review budget's, so the module's alone.
check_reference_phrase task-loop.md "in the form and with the status [Deciding under unattended](#deciding-under-unattended) gives"
check_member_phrase "change-workflow" "\`run.scope-overflow\` answers a scope decision about work beyond the promise from \`unattended\` up"
check_member_phrase "openspec-apply" "\`run.scope-overflow\`, which the loop reads from \`unattended\` up"

# The plan command group: each command is generated, points at its skill and
# says it passes no --workflow, so it runs the default tier; the skills that
# take a --workflow=<name> flag no longer describe a /plan: command as
# passing one.
while IFS=$'\t' read -r flow command skill; do
  file="$root/.claude/commands/$flow/$command.md"
  [[ -f "$file" ]] || fail "$flow's command $command has no $file"
  grep -Fqx "@../../../.agents/skills/$skill/SKILL.md" "$file" ||
    fail "$file does not point at $skill"
  grep -Fq "It passes no \`--workflow\`, so it runs the repository's default tier." "$file" ||
    fail "$file does not say it passes no --workflow"
  if grep -Fq -- '--workflow=' "$file"; then
    fail "$file tells the skill to pass --workflow=<value>"
  fi
  [[ -f "$root/.github/prompts/$flow-$command.prompt.md" ]] ||
    fail "$flow's command $command has no Copilot prompt"
done < <(cd "$root" && python3 -I -c '
import sys
sys.path.insert(0, ".")
from tools.planning.workflow import main
sys.exit(main(["commands"]))
')
[[ -f "$root/.claude/commands/plan/implement.md" ]] ||
  fail "the plan command group has no /plan:implement"
check_member_phrase "openspec-apply" "[--workflow=<name>]"
check_member_phrase "openspec-apply" "a \`/plan:*\` command passes no \`--workflow\`"
check_member_phrase "openspec-propose" "a \`/plan:*\` command passes no \`--workflow\`"
check_member_phrase "openspec-refine" "a \`/plan:*\` command passes no \`--workflow\`"
check_member_phrase_absent "openspec-apply" "\`/plan:implement\` names \`plan\`"
check_member_phrase_absent "openspec-propose" "\`/plan:plan\` passes"
check_member_phrase_absent "openspec-refine" "\`/plan:refine\` names \`plan\`"
check_member_phrase "openspec-configure" "the three tiers"
check_member_phrase "openspec-configure" "\`fast\` (the template's default"
check_member_phrase "openspec-configure" "\`standard\` (review every work package"
check_member_phrase "openspec-configure" "\`strict\` (review every task"
check_member_phrase "openspec-configure" "the tier's profile"
check_member_phrase_absent "openspec-configure" "\`spec\` (review every task)"
check_member_phrase "openspec-apply" "the workflow that applies, with the source of each"
check_member_phrase "openspec-apply" "so a run that resumes later"
check_member_phrase "openspec-configure" "It writes five files and nothing else"
check_member_phrase "openspec-configure" "the repository answer does not reach this person while their local line sets the key"
# Configure offers the parallel limit as one of a tier's keys only with the
# module; without it the list ends at the refine setting, and no line of the
# skill names the limit's value.
check_member_phrase "openspec-configure" "the \`refine\` setting and the \`parallel\` limit."
check_member_phrase "openspec-configure" "Never offer \`full-unattended\` as a tier's level"
check_member_phrase "openspec-propose" "other than what the resolver prints"

# Configure interviews about the repository's defaults, keeps a personal
# override out of every tracked file, and checks both registries.
for phrase in "one question at a time" "current value" ".agents/workflow.toml" \
  ".agents/models.local.toml" "never to a tracked file" "make workflow-check" \
  "make models-check"; do
  check_member_phrase "openspec-configure" "$phrase"
done

# Configure also reviews every preference key, one at a time, recommends ask
# where nothing shows otherwise, writes the repository's answer and the
# person's to different files, and checks the preference files.
# shellcheck disable=SC2016 # the phrases hold literal backtick spans
for phrase in "preferences list" "recommendation of \`ask\`" \
  "preferences remember <key> <value>" "\`.agents/preferences.toml\`" \
  "\`.agents/preferences.local.toml\`" "make preferences-check" \
  "standing-answers.md#answers-that-are-never-offered"; do
  check_member_phrase "openspec-configure" "$phrase"
done
check_reference_phrase task-review.md "its Acceptance criteria"
check_reference_phrase task-loop.md "on \`strict\` the task's whole work package"
check_reference_phrase task-loop.md "work-package file by name when its block gained"
check_reference_phrase task-loop.md "ride the next commit the loop makes, the next work package's"
check_reference_phrase task-review.md "note in its own block of the work-package file"

# Online, a check the session cannot run is deferred, recorded, discharged by
# a later run and reported by verify -- and only an unavailable one is.
check_reference_phrase task-loop.md "## In an online session"
check_reference_phrase task-loop.md "tools/dev/check-available.sh '<command>'"
check_reference_phrase task-loop.md "\`Deferred: <command> -- <reason the check gave>\`"
check_reference_phrase task-loop.md "**Only an unavailable command is deferred.**"
check_reference_phrase task-loop.md "**A toolchain change is never deferred.**"
check_reference_phrase task-loop.md "it discharges what earlier runs deferred"
check_reference_phrase task-loop.md "every deferred check still open, by task and command"
check_reference_phrase full-unattended.md "\`Deferred:\` checks"
check_member_phrase "openspec-verify" "**Deferred checks.**"
check_member_phrase "openspec-verify" "It does not block the archive"

# Validation in proportion to the change: focused checks, evidence reused,
# widening only for a named cause.
check_workflow_phrase() {
  local phrase="$1"
  grep -Fq -- "$phrase" <<<"$(flatten <"$root/.agents/skills/change-workflow/SKILL.md")" ||
    fail "change-workflow/SKILL.md does not name: $phrase"
}
for cause in "a focused check fails" "outside its planned \`Change:\` lines" \
  "the recorded evidence cannot support the claim" "the person asks"; do
  check_reference_phrase task-loop.md "$cause"
  check_workflow_phrase "$cause"
done
check_reference_phrase task-loop.md "whose scope changed since the commit that carries"
check_reference_phrase task-loop.md "only checks of the behavior it changes"
check_reference_phrase task-loop.md "the exact commands run and their result"
check_workflow_phrase "pending CI is not a pass"
check_member_phrase "openspec-propose" "the smallest existing command that covers"
check_member_phrase "openspec-propose" "\`make check\` in a task needs a reason"
check_member_phrase "openspec-propose" "only to repeat evidence"
check_member_phrase "openspec-verify" "only repeats evidence"
check_member_phrase "openspec-verify" "a planned \`make check\` with no reason"
check_member_phrase "openspec-verify" "rerun only the recorded checks whose scope changed"
check_member_phrase "openspec-verify" "make task-format-check"
check_member_phrase "openspec-verify" "the passing result recorded in its task's"
if grep -Fq "before the claim" "$root/.agents/skills/change-workflow/SKILL.md"; then
  fail "change-workflow/SKILL.md still asks for whole-suite checks before every claim"
fi
check_workflow_phrase "a toolchain change is one such case"

# AGENTS.md frames make check as CI's gate, run locally only for a cause.
validation="$(sed -n '/^## Validation$/,/^## /p' "$root/AGENTS.md")"
for phrase in "what CI's \`gate\` job runs" "a focused check fails" \
  "the recorded evidence cannot support the claim" "the person asks" \
  "pending CI is not a pass" "outside its planned \`Change:\` lines" \
  "a draft pull request runs only lint and formatting"; do
  grep -Fq -- "$phrase" <<<"$validation" ||
    fail "AGENTS.md's Validation section does not name: $phrase"
done

# The skills act on the document lister's list.
lister="tools/agents/doc_impact.py"
for name in openspec-propose openspec-update openspec-verify openspec-archive; do
  check_member_phrase "$name" "$lister"
done
check_member_phrase "openspec-propose" "Impact list as made stale"
check_member_phrase "openspec-propose" "Lister terms:"
check_member_phrase "openspec-update" "not already on the Impact list as made stale"
check_member_phrase "openspec-verify" "describes the old behavior is CRITICAL"
check_member_phrase "openspec-verify" "never changed is a WARNING"
check_member_phrase "openspec-archive" "offer to add those links"
check_member_phrase "openspec-archive" "Never add a link without the person's agreement: under \`ask\` that is a yes, under \`add\` the answer they recorded"
# The archive policy. A render keeps one variant of each statement: the tracked
# archive's phrases are checked where its block is kept, the ignored archive's
# where its block is.
check_member_phrase "openspec-archive" "the removal of \`openspec/changes/<name>/\` and the folder moved under \`openspec/changes/archive/\`"
check_member_phrase "openspec-archive" "The archive is tracked, so the archive's commit carries the moved folder"
check_member_phrase "openspec-archive" "archived with the top one; archive nothing on a lower layer's branch"
check_member_phrase "change-workflow" "\`openspec/changes/archive/\`, the tracked record of past changes"
check_member_phrase "code-review" "is kept there as part of the change's record"
grep -Fq -- "The archive is tracked: it is the history of what each change proposed" <<<"$(flatten <"$root/AGENTS.md")" ||
  fail "AGENTS.md does not state that the archive is tracked"
check_member_phrase "openspec-archive" "relative to the linking document"
check_member_phrase "openspec-verify" "read it for accuracy rather than for being untouched"
for name in openspec-verify openspec-archive; do
  check_member_phrase "$name" "from the repository root"
done

# The reviewer is given the lister's documents and reports a stale one as fix.
review="$root/.agents/skills/change-workflow/references/task-review.md"
for phrase in "tools/agents/doc_impact.py" "the document lister's output" \
  "the reviewer does not run it" "still describes behavior the reviewed diff changed"; do
  grep -Fq -- "$phrase" "$review" ||
    fail "task-review.md does not name: $phrase"
done
check_reference_phrase task-loop.md "lists the tracked documents"
check_reference_phrase task-loop.md "doc_impact --base"

# The review cadence: resolved before the first task, and each cadence
# reviews its own diff.
check_reference_phrase task-loop.md "## The review cadence"
check_reference_phrase task-loop.md "tools.planning.change_settings resolve"
check_reference_phrase task-loop.md "--session-loop=<value>"
# The per-task bullet opens the same in both renders; each render's ending is
# checked in its own block.
check_reference_phrase task-loop.md "each task's staged changes, before its commit and before the"
check_reference_phrase task-loop.md "next task starts -- in a wave, in its work package's worktree before that work package's next task, as [Waves](#waves) says."
check_reference_phrase task-loop.md "the work package's staged changes"
check_reference_phrase task-loop.md "git merge-base"
check_reference_phrase task-loop.md "no review, and the implement steps are unchanged"
check_reference_phrase task-loop.md "The stop report names the cadence and where it came from"
check_reference_phrase task-review.md "the diff its cadence names"
check_workflow_phrase "resolves the run's cadence"

# A resumed run runs the review it owes, fix rounds are capped, and a clean
# review is one line.
check_reference_phrase task-loop.md "find the last review scope the cadence owes"
check_reference_phrase task-loop.md "that has no heading in \`review.md\` naming it"
check_reference_phrase task-loop.md "Under \`none\` nothing is owed"
check_reference_phrase task-loop.md "ending \`-- clean\`, with no body"
check_reference_phrase task-loop.md "reads only the fix diff"
check_reference_phrase task-loop.md "still open after that second round stops the run"

# The walkthrough reviews every open decision with the person, in order,
# and never decides or archives.
check_member_phrase "openspec-walkthrough" "decisions.md"
check_member_phrase "openspec-walkthrough" "tools.planning.decisions open"
check_member_phrase "openspec-walkthrough" "one at a time in"
check_member_phrase "openspec-walkthrough" "strict \`D-NNN\` order"
check_member_phrase "openspec-walkthrough" "Wait for the answer"
check_member_phrase "openspec-walkthrough" "openspec-update"
check_member_phrase "openspec-walkthrough" "it never edits a ticked task, and never archives"
check_member_phrase "openspec-walkthrough" "disable-model-invocation"

# Archiving refuses while a decision is open or a work package parked.
check_member_phrase "openspec-archive" "all five hold"
check_member_phrase "openspec-archive" "tools.planning.decisions open"
check_member_phrase "openspec-archive" "suggesting \`openspec-walkthrough\`"
check_member_phrase "openspec-archive" "repaired by hand rather than a blocking entry"
check_member_phrase_absent "openspec-archive" "all three hold"

# A defaulted entry is the run's own recommendation: it does not block the
# archive, which keeps it as the record; the walkthrough offers it with the
# two answers and never assumes one, finds a folder already archived on the
# branch and reverts that archive before a change; verify only suggests it.
check_member_phrase "openspec-archive" "A \`defaulted\` entry"
check_member_phrase "openspec-archive" "does not block"
check_member_phrase "openspec-archive" "keeps its status \`defaulted\` as the record that no person reviewed it"
check_member_phrase "openspec-walkthrough" "offer to review its \`defaulted\` entries"
check_member_phrase "openspec-walkthrough" "with the same two answers, \`accepted\` or \`changed\`"
check_member_phrase "openspec-walkthrough" "stays \`defaulted\`, never set to \`accepted\`"
check_member_phrase "openspec-walkthrough" "openspec/changes/archive/[0-9][0-9][0-9][0-9]-[0-9][0-9]-[0-9][0-9]-<name>/"
check_member_phrase_absent "openspec-walkthrough" "archive/*-<name>/"
# An archived change on a tracked archive is found by the commit that added its
# folder; on an ignored one, by the commit that deleted its open .openspec.yaml,
# and its folder is read from the local archive.
check_member_phrase "openspec-walkthrough" "git diff --name-only --diff-filter=A origin/main...HEAD -- 'openspec/changes/archive/*/.openspec.yaml'"
check_member_phrase "openspec-walkthrough" "When it prints no commit, the archive was never committed"
check_member_phrase "openspec-walkthrough" "git log -1 --diff-filter=A --format=%H -- <archived folder>/.openspec.yaml"
check_member_phrase "openspec-walkthrough" "Where none is \`changed\`, record them in the archived folder's \`decisions.md\`"
check_member_phrase "openspec-walkthrough" "only the walkthrough's own commit follows, recording the answers in the archived folder"
check_member_phrase "openspec-walkthrough" "git revert --no-commit <archive commit>"
check_member_phrase "openspec-walkthrough" "never a rewrite"
check_member_phrase "openspec-walkthrough" "records \`changed\` in the restored \`decisions.md\`"
check_member_phrase "openspec-walkthrough" "\`openspec-update\`, \`openspec-apply\`, \`openspec-verify\` on the new \`HEAD\` and \`openspec-archive\` again"
check_member_phrase "openspec-verify" "Each \`defaulted\` entry"
check_member_phrase "openspec-verify" "is a SUGGESTION naming the entry, its \`What:\` and \`openspec-walkthrough\`"
# The walkthrough finds the commit that carried a decision on an archived
# change through its open path, past the archive's deletion of it.
check_member_phrase "openspec-walkthrough" "git log -S 'D-NNN' --diff-filter=AM --oneline -- openspec/changes/<name>/decisions.md"
check_member_phrase "openspec-walkthrough" "keeps the open path"
# A revert that conflicts is aborted and left to the person.
check_member_phrase "openspec-walkthrough" "git revert --abort"
check_member_phrase "openspec-walkthrough" "never resolves a spec conflict itself"
# An archived change with no changed answer stays archived.
check_member_phrase "openspec-walkthrough" "the change stays archived"
check_member_phrase "openspec-walkthrough" "only the walkthrough's own commit follows"
# A commit that carries the archive revert is always offered locally: the
# revert changes openspec/specs/ and documents outside the change folder,
# which a `walkthrough.commit` answer of `commit` does not cover.
check_member_phrase "openspec-walkthrough" "The \`commit\` answer does not cover a commit that carries the staged revert of an archive commit"
check_member_phrase "openspec-walkthrough" "locally that commit is always offered, as under \`ask\`"
check_member_phrase "openspec-walkthrough" "there, resolve the key with \`--session=ask\`, as on \`main\`"
check_member_phrase "openspec-walkthrough" "locally that commit is offered even under \`commit\`"
check_member_phrase_absent "openspec-walkthrough" "and the revert of an archive commit that a"
# A defaulted heading is found by its heading alone, trailing blanks allowed.
for name in openspec-walkthrough openspec-verify; do
  check_member_phrase "$name" "grep -nE '^## D-[0-9]{3} -- .* -- defaulted[[:space:]]*\$'"
  check_member_phrase_absent "$name" "grep -n -- '-- defaulted\$'"
done
# An open or parked entry never reaches main unreviewed; a defaulted one does,
# as the run's own recommendation.
check_member_phrase "openspec-walkthrough" "a \`defaulted\` entry reaches it as the run's own recommendation"
check_member_phrase_absent "openspec-walkthrough" "so none reaches \`main\` unreviewed"

# The autonomy level: the hard stops no level resolves, and the stops each
# level makes.
check_reference_phrase task-loop.md "## The autonomy level"
check_reference_phrase task-loop.md "### Hard stops"
check_reference_phrase task-loop.md "### Stops by level"
check_reference_phrase task-loop.md "resolves one by a decision of its own, records one in"
check_reference_phrase task-loop.md "an unplanned change to a recorded contract or fixture"
# Locally only the flag a run is started with keeps full-unattended.
# shellcheck disable=SC2016 # backticks are literal Markdown code spans in the phrase
check_reference_phrase task-loop.md "In a local session only the flag \`--autonomy=full-unattended\` the run's start passes keeps the level"
# A first golden -- a recorded file the change adds whose path is absent from
# the remote's main -- is a decision, tested by one command rather than by the
# run's judgment; a recorded file on main, edited or re-baselined, stays a stop.
# shellcheck disable=SC2016 # backticks are literal Markdown code spans in the phrases
for phrase in \
  "A first golden the task list never planned is not this stop: a recorded file the change itself adds, whose path is absent from the remote's \`main\`" \
  "Where the fetch fails, or \`git rev-parse --verify --quiet origin/main\` resolves nothing, no file is a first golden and the hard stop stands" \
  "\`<path>\` as \`git diff --name-only\` prints it, from the repository root" \
  "A planned first golden or re-baseline is neither: its task carries it" \
  "\`git cat-file -e origin/main:<path>\`" \
  "The test is that command, not the run's judgment" \
  "A first golden is a \`decide\` finding at the run's level" \
  "A recorded file present on \`origin/main\`, edited or re-baselined without a task planning it, stays this hard stop unless \`grants:\` names \`recorded-contract\`"; do
  check_reference_phrase task-loop.md "$phrase"
done
# An unplanned lockfile edit is a toolchain stop in its own right, next to the
# dependency whose license forbids redistribution; both stay one class.
check_reference_phrase task-loop.md "a toolchain or dependency change the task list never planned, such as a new, upgraded or downgraded tool or dependency, a changed base image, or an edit to a lockfile;"
check_reference_phrase task-loop.md "separately, and planned or not, a dependency whose license forbids redistribution entering the repository, an image or a lockfile, the other half of the same toolchain stop;"
# Both halves are one grantable class, and a planned toolchain change still
# defers nothing online.
check_reference_phrase task-loop.md "\`toolchain\` (the unplanned toolchain change, and the dependency whose license forbids redistribution)"
check_reference_phrase task-loop.md "An unplanned one is a hard stop online as everywhere, and the install commands of a planned one are never deferred either"
check_reference_phrase task-loop.md "a value that looks like a credential"
check_reference_phrase task-loop.md "a decision about scope, about architecture or about a compatibility promise"
check_reference_phrase task-loop.md "These end the run under every level, \`unattended\` included"
check_reference_phrase task-loop.md "### Blockers that park under \`unattended\`"
check_reference_phrase task-loop.md "parks that work package instead of ending the run"
check_reference_phrase task-loop.md "pushes nothing from then on"
check_reference_phrase task-loop.md "The stop report names the level and where it came from"
check_workflow_phrase "its autonomy level"

# The stop report names both settings, and a clean review is committed with
# its scope whether it is a section or the heading-only line.
check_reference_phrase task-loop.md "the cadence the run reviewed at and the level it ran at"
check_reference_phrase task-loop.md "section or its \`-- clean\` line, and the \`decisions.md\` entries"

# An unattended run decides conservatively and records it, parks a work
# package it cannot finish, and ends verified.
check_reference_phrase task-loop.md "## Deciding under unattended"
check_reference_phrase task-loop.md "## Parking under unattended"
check_reference_phrase task-loop.md "## The unattended end"
check_reference_phrase task-loop.md "by the most conservative option"
check_reference_phrase task-loop.md "tools.planning.decisions check"
check_reference_phrase task-loop.md "git stash push --include-untracked"
check_reference_phrase task-loop.md "every work package that no unmet dependency ties"
check_reference_phrase task-loop.md "restored once"
check_reference_phrase task-loop.md "runs \`openspec-verify\` before its stop report"

# The entry skills resolve both settings and state them.
check_member_phrase "openspec-apply" "tools.planning.change_settings resolve"
check_member_phrase "openspec-apply" "--session-loop"
check_member_phrase "openspec-apply" "--session-autonomy"
check_member_phrase "openspec-propose" "loop:"
check_member_phrase "openspec-propose" "autonomy:"
check_member_phrase "openspec-propose" "only when the person asked for"

# A change may carry a `profile:` line, which the format check deliberately
# does not read -- so propose says when to write it, and the resolver's
# consumers name every setting it resolves.
check_member_phrase "openspec-propose" "a \`profile:\` line"
check_member_phrase "openspec-propose" "it is written only when the person asked for it, or for Fable, while this change is planned"

# The propose skill's profile table has a row for each recommendable profile
# and calls balanced the default where the signals disagree.
propose_skill="$root/.agents/skills/openspec-propose/SKILL.md"
for profile in economy guarded balanced best; do
  grep -q "^| \`$profile\` |" "$propose_skill" ||
    fail "openspec-propose/SKILL.md profile table has no \`$profile\` row"
done
# The table has no frontier row in any render (the prose below it may name
# frontier, so only table rows count).
if grep -q "^| \`frontier\` |" "$propose_skill"; then
  fail "openspec-propose/SKILL.md profile table has a \`frontier\` row, which it must not"
fi
# The extra profiles' rows are checked where the module keeps them.
for profile in light strong; do
  grep -q "^| \`$profile\` |" "$propose_skill" ||
    fail "openspec-propose/SKILL.md profile table has no \`$profile\` row"
done
balanced_row="$(grep "^| \`balanced\` |" "$propose_skill")"
grep -Fq "the default where the signals disagree" <<<"$balanced_row" ||
  fail "openspec-propose/SKILL.md does not call balanced the default where the signals disagree"
check_member_phrase "openspec-apply" "the cadence, the level, the change's profile"
check_reference_phrase task-loop.md "the change's model profile, the parallel limit, the testing mode"
check_reference_phrase task-loop.md "the profile it reports for"

# Step models: each step names the role it runs as, says its turn already
# runs on the adapter's model, resolves what the registry recommends for
# this run, and never refuses over it.
for member in openspec-configure openspec-explore openspec-propose \
  openspec-refine openspec-grill openspec-update openspec-verify \
  openspec-walkthrough openspec-archive; do
  check_member_phrase "$member" "## Model"
  check_member_phrase "$member" "tools.agents.step_models resolve --harness claude"
  check_member_phrase "$member" "never refuses over a model"
  check_member_phrase "$member" "with no one typing \`/model\`"
done
check_member_phrase "openspec-configure" "--roles configure"
check_member_phrase "openspec-explore" "--roles explore"
check_member_phrase "openspec-propose" "--roles propose"
check_member_phrase "openspec-refine" "--roles refine"
check_member_phrase "openspec-grill" "--roles grill"
check_member_phrase "openspec-update" "--roles update"
check_member_phrase "openspec-verify" "--roles verify"
check_member_phrase "openspec-walkthrough" "--roles walkthrough"
check_member_phrase "openspec-archive" "--roles archive"

# A step that acts on an existing change resolves on that change's profile:
# it reads the change's settings and passes `--change-profile` in its own
# resolver invocation -- not merely in the sentence that says when to leave
# the flag off, which a bare `--change-profile` would match on its own. A
# step with no change folder to read -- explore, and propose, which creates
# it -- passes neither.
for member in openspec-update openspec-refine openspec-verify \
  openspec-walkthrough openspec-archive; do
  check_member_phrase "$member" "tools.planning.change_settings resolve openspec/changes/"
  check_member_phrase "$member" "--change-profile <the profile that printed>"
done
for member in openspec-explore openspec-propose; do
  check_member_phrase_absent "$member" "--change-profile"
done

# The loop's two parts run on their own roles, and the entry skill
# translates its flags into the resolver's.
check_reference_phrase task-loop.md "## The models"
check_reference_phrase task-loop.md "--roles implement,review"
check_reference_phrase task-loop.md "the resolved \`review\` model"
# The entry skill names all four of a change's settings. The cadence and
# the level were named in its own text; the model profile was not, so a
# reader of the skill could not tell the setting existed. Matched against
# the flattened file, since the sentence wraps.
workflow_skill="$root/.agents/skills/change-workflow/SKILL.md"
for phrase in "the change's model profile names" "\`profile:\` line" \
  ".agents/models.local.toml" "references/task-loop.md#the-models"; do
  grep -Fq -- "$phrase" <<<"$(flatten <"$workflow_skill")" ||
    fail "change-workflow/SKILL.md does not name the change's model profile: $phrase"
done
check_member_phrase "openspec-apply" "## Models"
check_member_phrase "openspec-apply" "--change-profile"
check_member_phrase "openspec-apply" "--selected"

# The role is pinned in the recommendation a person reads, not only in the
# resolver call, and a section never carries a second step's role.
for member in openspec-configure openspec-explore openspec-propose \
  openspec-refine openspec-grill openspec-update openspec-verify \
  openspec-walkthrough openspec-archive; do
  role="${member#openspec-}"
  check_member_phrase "$member" "Recommended for $role:"
  # The adapter's model comes from the role the canonical skill names.
  check_member_phrase "$member" "role: $role"
  for other in configure explore propose refine grill update verify walkthrough \
    archive; do
    [[ "$other" == "$role" ]] && continue
    check_member_phrase_absent "$member" "--roles $other"
    check_member_phrase_absent "$member" "Recommended for $other:"
  done
done
# A step that cannot tell its own model still says what is recommended.
check_member_phrase "openspec-archive" "when the turn's model is unknown"
# The stop report carries the models the run actually used.
check_reference_phrase task-loop.md "the models the run resolved"

# --- Waves: how a run executes work packages that share no footprint.
check_reference_phrase task-loop.md "## Waves"
check_reference_phrase task-loop.md "tools.planning.waves outside"
check_reference_phrase task-loop.md "wave/<change>/WP-NNN"
check_reference_phrase task-loop.md "in a git worktree of its"
check_reference_phrase task-loop.md "\`review.md\` and \`decisions.md\` are written on the change"
check_reference_phrase task-loop.md "git merge --no-ff"
check_reference_phrase task-loop.md "for each work package in work-package"
check_reference_phrase task-loop.md "reviews the work package in its worktree before its merge"
check_reference_phrase task-loop.md "merged work package needs no review after its merge"
check_reference_phrase task-loop.md "committed on the change branch once, before the wave's first"
check_reference_phrase task-loop.md "the branch is reviewed once after the run's last task, as on a serial run"
check_reference_phrase task-loop.md "committed once there with its fixes"
check_reference_phrase task-loop.md "does not cover stays"
check_reference_phrase task-loop.md "A merge that conflicts is aborted"
check_reference_phrase task-loop.md "again serially from the change branch once the wave is over"
# Under per-task a wave reviews each task in its worktree before that work
# package's next task, so the cadence no longer forces a run serial.
check_reference_phrase task-loop.md "Under \`per-task\` a wave's work package runs one implementer per task"
check_reference_phrase task-loop.md "only then starts that work package's next task"
check_reference_phrase task-loop.md "\`git diff --cached <base sha>\` in that worktree"
check_reference_phrase task-loop.md "the \`per-task\` cadence does not force it"
check_reference_phrase task-loop.md "its work packages, rerun in one invocation"
check_reference_phrase task-loop.md "git worktree remove"
check_reference_phrase task-loop.md "its sub-branch deleted; a sub-branch is never"
check_reference_phrase task-loop.md "pushed, and the change branch is what a push"
check_reference_phrase task-loop.md "no subagent with worktree isolation"
check_reference_phrase task-loop.md "3 locally and 2 online"
check_reference_phrase task-loop.md "### How a wave stops"
check_reference_phrase task-loop.md "A wave is one boundary, so a run at the"
check_reference_phrase task-loop.md "parks it inside the wave"
check_reference_phrase task-loop.md "lets each running task finish"
check_reference_phrase task-loop.md "names every worktree left with"
check_reference_phrase task-loop.md "the parallel limit and its source, each wave the run ran"
check_reference_phrase task-loop.md "sub-branch, is still there"
# The limit line and its source are named in both renders, and so is the serial
# command that takes the next work package at a limit of 1.
check_reference_phrase task-loop.md "tools.planning.waves next"
check_reference_phrase task-loop.md "the parallel limit and its source"
# The entry skill resolves the parallel limit beside the cadence and the level.
check_member_phrase "openspec-apply" "--parallel=<n>"
check_member_phrase "openspec-apply" "--session-parallel="
check_member_phrase "openspec-apply" "state the workflow that applies, the cadence, the level, the parallel limit and the testing mode"

# --- Phrases a root document names, and phrases it must not.
check_root_phrase() {
  local file="$1" phrase="$2"
  grep -Fq -- "$phrase" <<<"$(flatten <"$root/$file")" || fail "$file does not name: $phrase"
}
check_root_phrase_absent() {
  local file="$1" phrase="$2"
  if grep -Fq -- "$phrase" <<<"$(flatten <"$root/$file")"; then
    fail "$file names $phrase, which it must not"
  fi
}
# The decision-log format says a defaulted entry does not block the archive.
check_root_phrase docs/development/task-format.md "a \`defaulted\` entry never blocks"
check_root_phrase AGENTS.md "a \`defaulted\` entry reaches it as the run's own recommendation"
check_root_phrase AGENTS.md "a first golden the tasks never planned, a recorded file the change adds whose path is absent from \`origin/main\`, is decided rather than stopped"
check_root_phrase_absent AGENTS.md "so nothing a run decided reaches \`main\` unreviewed"
# The loop's resource rule and its wave section do not contradict each other.
check_reference_phrase task-loop.md "A wave is the one case that runs several implementers at once"
check_root_phrase AGENTS.md "four lines in its"
check_root_phrase AGENTS.md "the most work packages one wave runs at the same"

# --- The review budget: measured and reported in every render; the cuts it
# calls for, and their layers, are the advanced-runs module's.
check_reference_phrase task-loop.md "## The review budget"
check_reference_phrase task-loop.md "tools.planning.stack budget"
check_reference_phrase task-loop.md "It prints the reviewable lines since the base"
check_reference_phrase task-loop.md "the review budget at the stop"
check_reference_phrase task-loop.md "number -- that count is not acted on as a cut, and the stop report names"
check_reference_phrase task-loop.md "the stop report names the note"
check_reference_phrase task-loop.md "The loop measures that after each commit"
check_reference_phrase task-loop.md "run cuts at the next boundary whose validation passed"
check_reference_phrase task-loop.md "inside a work package or a wave. The budget is run again on the change"
check_reference_phrase task-loop.md "from the later of the last cut and that merge base after"
check_reference_phrase task-loop.md "merge conflicts the count is taken from the cut instead, because a"
check_reference_phrase task-loop.md "after which no unfinished work package remains, nor while a parked work"
check_reference_phrase task-loop.md "records the cut as a decision in"
check_reference_phrase task-loop.md "boundary instead and asks the person whether to cut"
check_reference_phrase task-loop.md "pending \`stack.md\` cut line"
check_reference_phrase task-loop.md "the review budget at the stop, the note where"

# --- Submitting and updating a stack, in the change workflow.
check_workflow_phrase "## Submitting a stack"
check_workflow_phrase "tools.planning.stack layers"
check_workflow_phrase "stack/<change>/L<n>"
check_workflow_phrase "\`full-unattended\` run reaches its end"
check_workflow_phrase "change has no open decision and \`openspec-verify\` has run on its"
check_workflow_phrase "the verify that follows it where the run"
check_workflow_phrase "can still be edited or removed"
check_workflow_phrase "entries \`open\` on \`main\`"
check_workflow_phrase "report which branches were pushed"
check_workflow_phrase "never retry on another branch name"
check_workflow_phrase "gh stack link --base main"
check_workflow_phrase "never rebase or force push any other branch"
check_workflow_phrase "never opens the layers as plain base-chained pull requests"
check_workflow_phrase "drops an empty commit"
check_workflow_phrase "with merge commits and never"
check_workflow_phrase "merging any layer's pull request needs its own request"
check_workflow_phrase "once every lower layer's pull"
check_workflow_phrase "a second \`openspec-verify\` on that layer's"
check_workflow_phrase "submitting or updating a stack"
# A stack's own branches, in the routing sentence; tools/agents/consent_rules.py
# holds AGENTS.md's statement of the rules. Stacks are the advanced-runs module's.
check_root_phrase AGENTS.md "\`change-workflow\` also covers submitting or updating a stack"

# --- A stacked change is archived, verified and walked through on its top
# --- layer, and openspec-apply names that order.
check_member_phrase "openspec-archive" "for a change with a \`stack.md\`"
check_member_phrase "openspec-archive" "is an ancestor of the remote's \`main\`"
check_member_phrase "openspec-archive" "name which layer is unmerged and stop"
check_member_phrase "openspec-archive" "Once all five hold"
check_member_phrase "openspec-archive" "archive nothing on a lower layer's branch"
check_member_phrase "openspec-archive" "reaches \`main\` unarchived with the lower layers"
check_member_phrase "openspec-verify" "On a stacked change's top layer"
check_member_phrase "openspec-verify" "reports a falsely missing update"
check_member_phrase "openspec-verify" "--base <first commit>~1"
check_member_phrase "openspec-walkthrough" "edits or removes that"
check_member_phrase "openspec-walkthrough" "no layer branch exists before submission"
check_member_phrase "openspec-walkthrough" "boundary commit whose validation passed"
check_member_phrase "openspec-apply" "change that left decisions the order is walkthrough"
check_member_phrase "openspec-apply" "a second \`openspec-verify\` on the top layer's"
check_member_phrase "openspec-apply" "and the archive needs a"

# --- A full-unattended run's end: what it does once the loop is finished.
check_unattended_phrase() {
  local phrase="$1"
  grep -Fq -- "$phrase" \
    "$root/.agents/skills/change-workflow/references/full-unattended.md" ||
    fail "full-unattended.md does not name: $phrase"
}
check_unattended_phrase "# A full-unattended run after verify"
check_unattended_phrase "tools.planning.decisions open"
check_unattended_phrase "exits 0, by running"
# The archive step adds a spec link only under the standing answer
# archive.spec-links `add`, names the documents lacking one under `ask`, names
# none under `skip`, and the pull request body lists the standing answers used.
for phrase in \
  "link of its own: it resolves \`archive.spec-links\` as" \
  "[the standing answers](standing-answers.md) say, and adds one only under" \
  "\`add\`, where the links go into the archive's commit. Under \`add\` or \`skip\`" \
  "it prints the record line. Under \`skip\` it neither adds nor names a link." \
  "the change touched and does not, to list it in the pull request body:" \
  "such a document is named, not edited." \
  "records any, and with the documents that lack a spec link and every standing" \
  "lack a spec link, and every standing answer the run used, each with its" \
  "key, its value and its source, as" \
  "[the used-answers list](standing-answers.md#the-used-answers-list) says;" \
  "a run that used none says so"; do
  check_unattended_phrase "$phrase"
done
if grep -Fq -- "link: that edit needs a person's yes" \
  "$root/.agents/skills/change-workflow/references/full-unattended.md"; then
  fail "full-unattended.md still says the run adds no spec link"
fi
check_unattended_phrase "pushes the session's branch, and only that"
check_unattended_phrase "review, against \`main\`, unless the person asked for a draft with"
check_unattended_phrase "run opens it through the session's GitHub tools. It is ready for"
check_unattended_phrase "body lists each one, and says that the walkthrough, verify and archive"
check_unattended_phrase "are owed before the merge."
check_unattended_phrase "draft state and its body stay as they are, and the run adds one comment"
check_unattended_phrase "It never opens a second one."
check_unattended_phrase "change is archived on its top layer once every lower layer has merged."
check_unattended_phrase "submits the stack only when no decision is open"
check_unattended_phrase "request and creates no layer branch, because a cut can still be"
check_unattended_phrase "when a work package is parked, when a hard"
check_unattended_phrase "the stop report says why no"
check_unattended_phrase "CLAUDE_CODE_REMOTE\` is \`true\`"
check_unattended_phrase "chosen, never defaulted"
check_workflow_phrase "references/full-unattended.md"
# Locally only the flag the run's start passes keeps the level, the run names
# the branch it will push first, and with no GitHub access it stops at the
# committed, archived branch with the push and the pull request owed.
for phrase in \
  "Online it runs from any source" \
  "Locally it runs only from the flag \`--autonomy=full-unattended\`, which \`openspec-ship\` passes on its hand-off" \
  "the source followed by \` -- named in the run's start for a local run\`" \
  "a tier or an \`autonomy:\` line alone never pushes a local branch" \
  "Starting the run by name -- \`openspec-ship\`, or \`openspec-apply\` with \`--autonomy=full-unattended\` -- is the request to push the session's branch" \
  "locally as well as online" \
  "nothing here covers a merge, auto-merge, a force push or a push to any other branch" \
  "states that it will push and open a pull request, naming the branch" \
  "## Without GitHub" \
  "no authenticated \`gh\`, no remote" \
  "reports that the push and the pull request are owed"; do
  check_reference_phrase full-unattended.md "$phrase"
done
check_root_phrase_absent .agents/skills/change-workflow/references/full-unattended.md "Only in an online session"
# The archive runs where only defaulted entries remain, and the body lists them.
for phrase in \
  "It exits 0 where only \`defaulted\` entries remain, or none: a \`defaulted\` entry never blocks the archive" \
  "lists each \`defaulted\` decision with its \`What:\` and \`Why:\`" \
  "lists each \`defaulted\` decision with its \`What:\` and \`Why:\`"; do
  check_reference_phrase full-unattended.md "$phrase"
done
# The walkthrough reviews defaulted entries on the branch only with an archive
# a clone keeps; an ignored archive is reviewed on the machine that archived it.
check_reference_phrase full-unattended.md "says that merging accepts them and that \`openspec-walkthrough\` can review them on the branch first"
check_member_phrase "openspec-ship" "reviews them on the branch first where the person wants to"
# Online any source starts the run by its own request, locally only the start
# by name; the reference covers what comes before the first task as well as
# the end; an earlier "don't push" or "don't commit", or a level stated in the
# turn that starts ship, keeps a local run from pushing; an unfinished local run
# pushes its named branch; and CI is waited on with gh in the background.
for phrase in \
  "Online, a run at this level from any source, a change's \`autonomy:\` line included, is started by its own request" \
  "Locally, only the start by name is" \
  "what the run does before its first task -- a statement naming the branch and, locally, a check that it can reach GitHub -- and its end" \
  "## A \"don't push\" or a \"don't commit\"" \
  "An earlier \"don't push\" or \"don't commit\" from the person in the session still holds during a local \`full-unattended\` run, one \`openspec-ship\` started included" \
  "Under \"don't push\" the run stops before the push, as [Without GitHub](#without-github) does, with the push and the pull request owed" \
  "Under \"don't commit\" \`openspec-ship\` does not commit and takes the local path of another level" \
  "A level the person states in the turn that starts \`openspec-ship\`, such as \"ship X, but supervised\", is passed as that level instead of \`--autonomy=full-unattended\`, so the run never pushes" \
  "A local run pushes the branch it named there too, under its start's consent, except without GitHub access or under a \"don't push\"" \
  "\`gh pr checks <number> --watch\`, run in the background" \
  "and \`gh\` for the comments and the single re-run"; do
  check_reference_phrase full-unattended.md "$phrase"
done
check_root_phrase_absent .agents/skills/change-workflow/references/full-unattended.md "adds the end and nothing else"
# The task loop's report and next step know a local full-unattended run pushes,
# and that push belongs to the run's end, not to the loop.
for phrase in \
  "whether the branch was pushed -- online, or locally by a \`full-unattended\` run, which pushes the branch it named -- or not" \
  "and locally, unless a \`full-unattended\` run pushed, pushing" \
  "nor, locally, push" \
  "A local \`full-unattended\` run's push is not the loop's: it belongs to that run's end"; do
  check_reference_phrase task-loop.md "$phrase"
done
check_root_phrase_absent .agents/skills/change-workflow/references/task-loop.md "whether the branch was pushed (online) or not (locally)"

# --- Driving the pull request's CI to green, and where the run stops.
check_unattended_phrase "## Driving CI"
check_unattended_phrase "it never waits in a sleep loop"
check_unattended_phrase "--roles drive"
check_unattended_phrase "--change-profile <name>"
check_unattended_phrase "run, not the subagent, pushes it"
check_unattended_phrase "after three failed attempts at one check"
check_unattended_phrase "red on \`main\` too: the change did not cause it"
check_unattended_phrase "only the top layer's pull request, whose head is the"
check_unattended_phrase "ends the run with one comment on that layer's pull request"
check_unattended_phrase "re-run at most once, and only when its job died before any"
check_unattended_phrase "a green draft is not a full"
check_unattended_phrase "never skips, disables or quarantines a test, never pushes an"
check_unattended_phrase "empty commit, never closes and reopens the pull request, never merges it"
check_unattended_phrase "and never enables auto-merge"
check_unattended_phrase "ends when every check on the pull request's head is green"
check_reference_phrase task-loop.md "the \`drive\` role of a \`full-unattended\` run"
check_reference_phrase task-loop.md "the same flags and the same \`--change-profile\`"
check_reference_phrase task-loop.md "everything said of \`unattended\` below holds for it"
check_reference_phrase task-loop.md "No schema defaults to"
check_reference_phrase task-loop.md "section says of \`unattended\` holds for"
check_root_phrase AGENTS.md "\`supervised\`, \`task\`, \`workpackage\`, \`unattended\` or \`full-unattended\`,"
check_root_phrase AGENTS.md "openspec-ship\` takes a request from one start to a ready-for-review pull"
check_root_phrase AGENTS.md "A speed tier (\`--workflow=<tier>\`, defined in \`.agents/workflow.toml\`: \`fast\`, \`standard\` and \`strict\`) bundles a schema with the change's cadence, level and profile, and may set its grants and its decisions line"
check_member_phrase "openspec-apply" "\`--draft\` asks a"
check_member_phrase "openspec-propose" "asks nothing and"

# --- openspec-ship: one request to one ready-for-review pull request.
check_member_phrase "openspec-ship" "disable-model-invocation: true"
check_member_phrase "openspec-ship" "the registry's default tier"
check_member_phrase "openspec-ship" "\`--workflow=<tier>\`"
check_member_phrase "openspec-ship" "Refuse \`--preset\`, with a message naming \`--workflow\`"
check_member_phrase "openspec-ship" "the fourth column"
check_member_phrase_absent "openspec-ship" "--preset=<name>"
check_member_phrase_absent "openspec-ship" "presets write"
check_member_phrase_absent "openspec-ship" "tools.planning.presets"
check_member_phrase "openspec-ship" "\`--draft\` | asks the run to open its pull request as a draft"
check_member_phrase "openspec-ship" "Refuse on \`main\` or the remote's default branch"
check_member_phrase "openspec-ship" "stop before writing anything and report the proposed split"
check_member_phrase "openspec-ship" "entry in the change's \`decisions.md\`, scope \`proposal\`"
check_member_phrase "openspec-ship" "offer the commit and stop there, naming"
check_member_phrase "openspec-ship" "Never merges a pull request, never enables auto-merge"
# Ship records its questions under the change's decisions setting, hands a
# full-unattended tier's change to apply with the flag locally as online,
# names the branch before the push, and stops where GitHub is not reachable; a
# tier at another level still stops locally after the commit.
for phrase in \
  "or \`defaulted\` where the change's \`decisions:\` setting is \`defaulted\`" \
  "locally as well as online, passing \`--draft\` through when the person gave it" \
  "state in one line that the run will push and open a pull request, naming the branch it will push" \
  "no authenticated \`gh\`, no remote" \
  "stops after the committed, archived branch and reports that the push and the pull request are owed" \
  "At a \`supervised\` tier (\`strict\`), or at any other run level, online it runs \`openspec-apply\` on the change; locally it stops after the commit, made or offered" \
  "The run level is \`full-unattended\` where the tier's level is \`unattended\`, and \`supervised\` where it is \`supervised\`" \
  "it replaces the run level" \
  "Every hand-off and commit condition in sections 3 and 5 compares the run level against \`full-unattended\`" \
  "Where the run level is \`full-unattended\`, starting this skill covers that commit" \
  "Where the run level is \`full-unattended\`, run \`openspec-apply\` on the change with \`--autonomy=full-unattended\`"; do
  check_member_phrase "openspec-ship" "$phrase"
done
check_member_phrase_absent "openspec-ship" "Online only: run \`openspec-apply\` on the change"
# The description qualifies the hand-off, and apply takes it as the start.
ship_description="$(frontmatter_block "$root/.agents/skills/openspec-ship/SKILL.md")"
for phrase in "locally only where the run level is \`full-unattended\`" "unattended\` or \`full-unattended"; do
  grep -Fq -- "$phrase" <<<"$ship_description" ||
    fail "openspec-ship's description does not say: $phrase"
done
check_member_phrase "openspec-apply" "started by \`openspec-ship\`"
check_member_phrase "openspec-apply" "A run started by \`openspec-ship\` counts as that request, locally as well as online"
check_member_phrase_absent "openspec-apply" "in an online session counts as that request"
check_member_phrase "openspec-apply" "locally that means the flag \`--autonomy=full-unattended\`"
# Apply says online any source starts the run by its own request, and its
# start line names the branch and, locally, checks GitHub access.
for phrase in \
  "online from any source, a change's \`autonomy:\` line included" \
  "At \`full-unattended\` the line also says that the run will push and open a pull request, naming the branch \`git branch --show-current\` prints" \
  "locally the run first checks that it can reach GitHub: \`gh auth status\` exits 0 and \`git remote get-url origin\` names a remote" \
  "full-unattended.md#without-github"; do
  check_member_phrase "openspec-apply" "$phrase"
done
# Ship commits the moved proposal's removal with the change folder, keeps an
# earlier "don't commit" or "don't push", and passes a level stated in its turn.
for phrase in \
  "commit the change folder by its paths, with the removal of the planning proposal propose moved in, and go on" \
  "A \"don't commit\" from the person earlier in the session still holds" \
  "takes the local path of another level: \`propose.commit\` resolved to \`ask\`, the commit offered, then the stop" \
  "An earlier \"don't push\" still holds too: the run stops before the push, with the push and the pull request owed" \
  "A level the person states in the turn that starts this skill, such as \"ship X, but supervised\", is passed as that level instead of \`--autonomy=full-unattended\`, so the run never pushes"; do
  check_member_phrase "openspec-ship" "$phrase"
done
# Propose's account of ship records a question under the decisions setting.
check_member_phrase "openspec-propose" "as an \`open\` decision, or a \`defaulted\` one where the change's \`decisions:\` setting is \`defaulted\`"

# --- openspec-ship's --autopilot flag. It stands for the standard tier with
# decisions defaulted, makes standard a tier the person passed, and refuses a
# conflicting --workflow or --decisions beside it, with nothing written. The
# retired openspec-autopilot skill, its adapters and its registry row are gone.
for phrase in \
  "\`--autopilot\` stands for \`--workflow=standard --decisions=defaulted\`" \
  "\`standard\` is then a tier the person passed, so its \`balanced\` profile stands" \
  "a path in \`[paths].strict\` refuses the tier rather than yielding to \`strict\`" \
  "names \`standard\` rather than the repository's default tier" \
  "makes \`workflow write\` write \`decisions: defaulted\`" \
  "a granted stop and a scope overflow stay \`open\`" \
  "A \`--workflow\` other than \`standard\` or a \`--decisions\` other than \`defaulted\` beside it is refused with nothing written, naming both flags" \
  "the same values given twice are accepted" \
  "A \`--draft\` or a level the person states in the turn is passed through"; do
  check_member_phrase "openspec-ship" "$phrase"
done
check_member_phrase_absent "openspec-ship" "openspec-autopilot"
[[ ! -e "$root/.agents/skills/openspec-autopilot" ]] ||
  fail "openspec-autopilot is retired, but .agents/skills/openspec-autopilot still exists"
for adapter in .claude/skills/openspec-autopilot/SKILL.md \
  .claude/commands/opsx/autopilot.md .github/prompts/opsx-autopilot.prompt.md; do
  [[ ! -e "$root/$adapter" ]] || fail "openspec-autopilot is retired, but its adapter $adapter still exists"
done
if awk -F'\t' '$1 == "openspec-autopilot" || $2 == "autopilot" { found = 1 } END { exit !found }' \
  "$root/tools/agents/tests/openspec_skills.tsv"; then
  fail "openspec_skills.tsv still lists the retired openspec-autopilot skill or its autopilot command"
fi
# The guides name the flag where they named the retired skill, and no guide
# names the skill or its command any more.
check_root_phrase AGENTS.md "\`openspec-ship\` with \`--autopilot\` (\`/opsx:ship --autopilot\`) stands for \`--workflow=standard --decisions=defaulted\`"
check_reference_phrase next-step.md "\`/opsx:ship --autopilot <request>\` is ship with \`--workflow=standard --decisions=defaulted\`"
check_reference_phrase next-step.md "with \`--autopilot\`, at the pull request, \`/opsx:walkthrough <change>\` where an \`open\` decision is owed"
for guide in AGENTS.md docs/development/agent-tooling.md .agents/skills/change-workflow/references/next-step.md; do
  check_root_phrase_absent "$guide" "openspec-autopilot"
  check_root_phrase_absent "$guide" "/opsx:autopilot"
done

# --- A tier creates the change, in place of the separate setting lines.
check_member_phrase "openspec-propose" "\`--workflow=<tier>\`"
check_member_phrase "openspec-propose" "tools.planning.workflow list"
check_member_phrase "openspec-propose" "workflow write"
check_member_phrase "openspec-propose" "the tier decides the schema"
check_member_phrase "openspec-propose" "an unknown tier stops the run with nothing created"
check_member_phrase "openspec-propose" "Refuse \`--preset\`, with a message naming \`--workflow\`"
check_member_phrase_absent "openspec-propose" "tell the person the tier does not apply to that schema"
check_member_phrase "openspec-propose" "the settings it set. If \`workflow write\` refuses, remove the change"
check_member_phrase_absent "openspec-propose" "--preset=<name>"
check_member_phrase_absent "openspec-propose" "presets write"
check_member_phrase_absent "openspec-propose" "tools.planning.presets"
check_member_phrase "openspec-propose" "folder just created, stop the run, and say so."

# --- Propose's closing report names the tier that fits its schema, and says
# it did not apply that tier.
check_member_phrase "openspec-propose" "\`fast\` for \`poc\`, \`strict\` for \`strict\` and \`standard\` for \`lean\`"
check_member_phrase "openspec-propose" "Without \`--workflow\`, the report names the tier"
check_member_phrase "openspec-propose" "one line on why it fits"
check_member_phrase "openspec-propose" "says it did not apply that tier"
check_member_phrase "openspec-propose" "keeps the settings the resolver printed"

# --- A parking holds only what an unmet dependency ties to it, and the
# walkthrough resumes the run once nothing is open or parked.
check_reference_phrase task-loop.md "tools.planning.waves held"
check_reference_phrase task-loop.md "that no unmet dependency ties to a parked one"
check_reference_phrase task-loop.md "to the end of the change"
check_member_phrase "openspec-apply" "tools.planning.waves held"
check_member_phrase "openspec-refine" "tools.planning.waves deps"
check_member_phrase "openspec-refine" "only on the person's answer"
check_member_phrase "openspec-propose" "naming a task, \`N.M\`"
check_member_phrase "openspec-walkthrough" "tools.planning.waves held"
check_member_phrase "openspec-walkthrough" "## Resuming the run"
check_member_phrase "openspec-walkthrough" "reads \`openspec-apply\`'s \`SKILL.md\` and runs it"
check_member_phrase "openspec-walkthrough" "nothing is \`open\` or \`parked\`"
check_member_phrase "openspec-walkthrough" "in the same question as its commit offer"
check_member_phrase "openspec-walkthrough" "never invokes it"
check_member_phrase "openspec-walkthrough" "it passes \`--autonomy=unattended\` and says so"
check_member_phrase "openspec-apply" "So does a run resumed by \`openspec-walkthrough\`"
check_reference_phrase task-loop.md "A parking scoped to the whole work package leaves it unmet"

# --- An agent proves a pull request before every push, and a full-unattended
# --- run carries the proof as a trailer on its own commits.
check_workflow_phrase "\`make ci-verify\`"
check_workflow_phrase "\`make ci-covers\`"
check_workflow_phrase "\`ci:skip\`"
check_workflow_phrase "gh pr edit <n> --add-label ci:skip"
check_workflow_phrase "gh pr edit <n> --remove-label ci:skip"
check_workflow_phrase "gh pr create --label ci:skip"
# The proof reaches main under either merge method: a squash keeps it in the
# squash message, a merge commit keeps the branch's commits themselves.
check_workflow_phrase "A \`CI-Verified\` proof in the branch's commits still reaches the gate on \`main\` either way"
check_workflow_phrase "a merge commit keeps the branch's commits themselves"
check_root_phrase AGENTS.md "\`make ci-verify\`"
check_root_phrase AGENTS.md "\`make ci-covers\`"
check_root_phrase AGENTS.md "docs/development/ci.md#when-ciskip-is-safe"
check_unattended_phrase "python3 -m tools.ci.evidence trailer"
check_unattended_phrase "git commit --trailer"
check_unattended_phrase "\`make ci-covers\`"
check_unattended_phrase "Never through \`make ci-record\`"
check_unattended_phrase "it carries no proof, and its"
check_unattended_phrase "sets the label before the push:"
check_unattended_phrase "The subagent stages its fix, runs \`make ci-verify\`"
check_workflow_phrase "stage the work, run \`make ci-verify\`, then commit the staged index"
check_workflow_phrase "run \`make ci-verify\` on the clean branch, then \`make ci-record\`"
check_workflow_phrase "when the commit that carries the proof was not requested, ask for it"
check_root_phrase AGENTS.md "when the commit that carries the proof was not requested, ask for it"
check_root_phrase AGENTS.md "stage the work, run \`make ci-verify\`, then commit the staged index"
# The verdict's base is the local origin/main, so each statement of the rule
# fetches it first.
check_workflow_phrase "git fetch origin main"
check_root_phrase AGENTS.md "git fetch origin main"
check_unattended_phrase "git fetch origin main"
check_reference_phrase task-loop.md "\`make ci-covers\` and removes \`ci:skip\` unless it"
check_reference_phrase task-loop.md "run \`make ci-covers\` and remove \`ci:skip\` unless it exits 0"

# --- The task loop commits each review scope after its review where its
# cadence has one.
check_reference_phrase task-loop.md "A scope is committed after its review where its cadence has one"
check_reference_phrase task-loop.md "under \`batch\` and \`none\` each work package is committed at its boundary"
check_reference_phrase task-loop.md "first commits the tasks of that scope it has finished and ticked"
check_reference_phrase task-loop.md "\`<base sha>..\`"
check_reference_phrase task-loop.md "The loop never amends, rebases or squashes a commit it made"
check_reference_phrase task-loop.md "stages each task it finishes by path and returns it uncommitted"
check_reference_phrase task-loop.md "follows the rule from its next scope"

# A scope's base never moves, a stop never commits what stopped it, and the
# lister's status column is read with the staged paths.
check_reference_phrase task-loop.md "the commit \`HEAD\` was when the scope began, whatever a stop committed inside it since"
check_reference_phrase task-loop.md "commits nothing and unstages the offending path"
check_reference_phrase task-loop.md "for staged work a document"

# Records ride the commit of the work they record, the budget runs after each
# commit, a parking commits the finished tasks first, and a rerun covers a
# later task of the same commit.
check_reference_phrase task-loop.md "The discharge record is an edit to \`tasks.md\` that rides the run's next commit"
check_reference_phrase task-loop.md "rides its scope's commit"
check_reference_phrase task-loop.md "or where no commit follows at the run's end"
check_reference_phrase task-loop.md "commit the work package's finished tasks by path"
check_reference_phrase task-loop.md "goes into the stash whole"
check_reference_phrase task-loop.md "names the finished tasks whose work it holds"
check_reference_phrase task-loop.md "or a later task in that same commit names one of its \`Change:\` paths"
check_reference_phrase task-loop.md "after each commit the loop makes"
check_reference_phrase task-loop.md "rides the next commit the loop makes"
check_member_phrase "openspec-verify" "a later task in that same commit names one of its \`Change:\` paths"
# A record with no scope after it is still committed, parking holds only the
# unfinished task wherever the scope is the work package, and a parking entry
# rides the next commit.
check_reference_phrase task-loop.md "run's end where no scope follows, as when every task was already ticked"
check_reference_phrase task-loop.md "\`per-task\`, where the work package's finished tasks are still"
check_reference_phrase task-loop.md "the entry rides the run's next"

# Parking inside a wave merges nothing unreviewed, and a blocker in a review
# or fix step stashes the work package whole.
check_reference_phrase task-loop.md "first reviewed in its worktree as a scope of their own"
check_reference_phrase task-loop.md "nothing of that work package is committed or merged"
check_reference_phrase task-loop.md "so its review never reads the wave's other merges"
check_reference_phrase task-loop.md "Where the blocker came in a task, under every cadence but"

# The implement-loop exception is one commit per review scope, with that
# scope's review fixes and records, not a commit per task and per fix.
# tools/agents/consent_rules.py holds AGENTS.md's statement of it, and that
# no skill restates it.
for file in AGENTS.md CLAUDE.md; do
  grep -Fq -- "each review fix" <<<"$(flatten <"$root/$file")" &&
    fail "$file still says the run commits each review fix"
done
for name in change-workflow openspec-apply; do
  check_member_phrase_absent "$name" "each review fix it makes"
done
check_member_phrase "openspec-apply" "one commit per reviewed scope"
check_member_phrase_absent "openspec-apply" "a fix commit when the review finds something"

# A resumed run's consent and a CI fix commit are stated for the scope rule.
check_member_phrase openspec-walkthrough "covers the commits the run makes"
check_unattended_phrase "Each fix commit is a commit of its own, unreviewed and not a"

# The merge step names how an agent merges once asked, and how a squashed
# branch's commits are resolved afterward.
for phrase in "a pull request nothing builds on merges by squash" \
  "make merge-method PR=<n>" "gh pr merge --squash" "gh pr merge --merge" \
  "merge still needs its own request" "git fetch origin pull/<n>/head" \
  "make absorb-squash PR=<n>" "make merge-guard" \
  "only when its pull request conflicts"; do
  check_workflow_phrase "$phrase"
done
check_workflow_phrase "stack's layer merges with a merge commit and is never squashed"

# The squash title follows the repository's setting, which names a one-commit
# pull request by its commit.
check_workflow_phrase "or its one commit's subject"

# Parking holds no finished work out of sight: a stash's finished tasks are
# unticked, named by the parked entry and ticked again by the restore.
check_reference_phrase task-loop.md "the finished tasks whose work it holds are unticked, with their \`Outcome:\` lines kept"
check_reference_phrase task-loop.md "names the finished tasks whose work it holds on an \`Unticked:\` line of its own"
check_reference_phrase task-loop.md "Unticked: 2.1, 2.2"
check_reference_phrase task-loop.md "the untick is made before this commit and committed in it"
check_reference_phrase task-loop.md "ticking again exactly the tasks its \`Unticked:\` line names"
check_reference_phrase task-loop.md "every standing answer the run used, each with its key, its value and its source"
check_reference_phrase task-loop.md "(standing-answers.md#the-used-answers-list)"
check_reference_phrase task-loop.md "any answer the skills the run reads inside itself used"
check_reference_phrase task-loop.md "the stash holds only the work of unticked tasks"
if grep -Fq -- "the stash holds only the unfinished one" <<<"$(flatten <"$root/.agents/skills/change-workflow/references/task-loop.md")"; then
  fail "change-workflow/references/task-loop.md still says the stash holds only the unfinished one"
fi
if grep -Fq -- "may not be reviewed yet" <<<"$(flatten <"$root/.agents/skills/change-workflow/references/task-loop.md")"; then
  fail "change-workflow/references/task-loop.md still says the tasks a met dependency needs may not be reviewed yet"
fi

# The walkthrough shows a parking's unticked tasks and says the restore ticks
# them again.
check_member_phrase openspec-walkthrough "its \`Unticked:\` line"
check_member_phrase openspec-walkthrough "ticks again exactly the tasks its \`Unticked:\` line names"

# Parking inside a wave follows the serial rule in the worktree.
check_reference_phrase task-loop.md "the serial rule holds in the worktree"

# Inside a wave the untick comes before the worktree's commit, as it does serially.
check_reference_phrase task-loop.md "First, as the serial rule's step 1 says"

# The next-step reference is the one place the rule every OpenSpec step follows
# is written: the preference it resolves, what each mode names, the nested-run
# rule, and ship's local and online behavior. It also has a row per step that
# names a normal and an aggressive next command.
next_step="$root/.agents/skills/change-workflow/references/next-step.md"
[ -f "$next_step" ] || fail "change-workflow/references/next-step.md does not exist"
check_reference_phrase next-step.md "suggest.mode"
check_reference_phrase next-step.md "uv run python -m tools.planning.preferences resolve suggest.mode"
check_reference_phrase next-step.md "A step under \`off\` names no next command"
check_reference_phrase next-step.md "A step under \`normal\` names the next step in order"
check_reference_phrase next-step.md "A step under \`aggressive\` names the command that goes furthest without a stop the change's resolved settings would hit"
check_reference_phrase next-step.md "never acts on the suggestion"
check_reference_phrase next-step.md "A skill read inside another skill's run prints no line of its own"
check_reference_phrase next-step.md "the step the person started prints the one line at its end"
check_reference_phrase next-step.md "For a request not yet proposed, the line names \`/opsx:ship <request>\`"
check_reference_phrase next-step.md "Online it runs to a ready pull request, and so does a local run whose run level is \`full-unattended\`"
check_reference_phrase next-step.md "at a \`supervised\` tier (\`strict\`), or at any other run level, it proposes locally and offers the commit, or makes it under \`propose.commit\`, and stops there"
check_reference_phrase next-step.md "The gate is clear where \`uv run python -m tools.planning.refine gate openspec/changes/<name>\` prints \`go\` or \`warn\`"
check_reference_phrase next-step.md "the line says to commit first or to switch to a branch"
check_reference_phrase next-step.md "starting that run is what covers the pull request, as the full-unattended exception in \`AGENTS.md#commits-pushes-and-pull-requests\` says"
check_reference_phrase next-step.md "\`/opsx:grill <change>\` or \`/opsx:update <change>\` for what the verdict left unsettled"
check_reference_phrase next-step.md "\`/opsx:walkthrough <change>\` where a decision is open or work is parked, checked before \`/opsx:archive\`"
check_reference_phrase next-step.md "for the one change, or the first of a split"
check_next_row() {
  local label="$1"
  # shellcheck disable=SC2016 # the backticks are literal Markdown in the table row, not expansions
  local row='\| `'"$label"'` \| [^|]*`/opsx:[a-z]+[^|]*\| [^|]*`/opsx:[a-z]+[^|]*\|'
  grep -Eq -- "$row" <<<"$(flatten <"$next_step")" ||
    fail "change-workflow/references/next-step.md has no row giving a normal and an aggressive next command for $label"
}
for step in explore grill propose refine apply walkthrough verify archive update configure ship; do
  check_next_row "/opsx:$step"
done
check_next_row write-proposal

# Each step's closing section links that rule, names suggest.mode and says the
# suggestion is never acted on. write-proposal's sentence sits inside its
# openspec block, so a repository generated without OpenSpec keeps no link to a
# reference it does not ship.
next_step_link='](../../../.agents/skills/change-workflow/references/next-step.md)'
check_step_suggestion() {
  local name="$1" text="$2"
  grep -Fq -- "$next_step_link" <<<"$text" ||
    fail "$name does not link change-workflow/references/next-step.md"
  # shellcheck disable=SC2016 # the backticks are literal Markdown to search for, not expansions
  grep -Fq -- '`suggest.mode`' <<<"$text" ||
    fail "$name does not name \`suggest.mode\`"
  grep -Fq -- 'never acts on the suggestion' <<<"$text" ||
    fail "$name does not say it never acts on the suggestion"
  # shellcheck disable=SC2016 # the backticks are literal Markdown to search for, not expansions
  grep -Fq -- 'This skill, under `suggest.mode`, names' <<<"$text" ||
    fail "$name does not open its sentence with \"This skill, under \`suggest.mode\`, names\""
}
for step in explore grill propose refine apply verify walkthrough archive update configure ship; do
  check_step_suggestion "openspec-$step/SKILL.md" \
    "$(flatten <"$root/.agents/skills/openspec-$step/SKILL.md")"
done
write_proposal="$root/.agents/skills/write-proposal/SKILL.md"
check_step_suggestion "write-proposal/SKILL.md (its openspec block)" \
  "$(openspec_block "$write_proposal" | flatten)"
# update is also read inside a walkthrough's run, so its sentence says so; the
# nested-run list in next-step.md names that walkthrough.
check_member_phrase openspec-update "unless another skill's run is reading it"
check_reference_phrase next-step.md "a walkthrough running update"
# ship's sentence keeps its unless-clause for a run that reads it.
check_member_phrase openspec-ship "unless another skill's run is reading it"
# The ship paragraph names the entries that stay open and are owed a walkthrough.
check_reference_phrase next-step.md "except a decision under a granted stop and a scope-overflow narrowing, which stay \`open\` and are owed a walkthrough"

# The standing-answers reference is the one place the lookup every skill with a
# standing answer follows is written: the precedence, the session statement,
# "don't commit", the record line, `ask`, the used-answers listing and the
# answers that are never offered.
standing_answers="$root/.agents/skills/change-workflow/references/standing-answers.md"
[ -f "$standing_answers" ] || fail "change-workflow/references/standing-answers.md does not exist"
check_reference_phrase standing-answers.md "uv run python -m tools.planning.preferences resolve <key>"
check_reference_phrase standing-answers.md "--session=<value>"
check_reference_phrase standing-answers.md "the value the person stated this session"
check_reference_phrase standing-answers.md "a value stated in the session, then \`.agents/preferences.local.toml\`, then \`.agents/preferences.toml\`, then \`ask\`"
check_reference_phrase standing-answers.md "\"don't commit\" in the session resolves every \`commit\` key to \`ask\`"
check_reference_phrase standing-answers.md "\`archive.commit\`, \`walkthrough.commit\` and \`propose.commit\`"
check_reference_phrase standing-answers.md "\`--session=ask\`"
check_reference_phrase standing-answers.md "until the person lifts it"
check_reference_phrase standing-answers.md "uv run python -m tools.planning.preferences record <key>"
check_reference_phrase standing-answers.md "prints one record line"
check_reference_phrase standing-answers.md "standing answer \`<key>\` = \`<value>\` (\`<file>\`)"
check_reference_phrase standing-answers.md "Where the value is \`ask\`, the skill asks exactly as it does without the key"
check_reference_phrase standing-answers.md "A \`commit\` answer covers that skill's own result only and never applies on \`main\`"
check_reference_phrase standing-answers.md "no push, no pull request, no merge, no amend, no rebase and no other file"
check_reference_phrase standing-answers.md "Where the declaring skill's own limit excludes the case"
check_reference_phrase standing-answers.md "each needs its own request, or the session rule \`AGENTS.md#commits-pushes-and-pull-requests\` states"
check_reference_phrase standing-answers.md "stop report lists every standing answer the run used"
check_reference_phrase standing-answers.md "pull request body lists every standing answer the run used"
check_reference_phrase standing-answers.md "its key, its value and its source"
check_reference_phrase standing-answers.md "No standing answer covers, and none is ever offered for, a push, a pull request, a merge, a credential-looking value, a never-commit path, a gate or a prerequisite"
check_reference_phrase standing-answers.md "\`make preferences-check\` rejects a key that would"

# The remember offer is written once: when it is made, what a yes writes, and
# that the tracked file is written only on the person's saying so and left
# uncommitted. Each declaring skill links it.
check_reference_phrase standing-answers.md "offers \"remember this for the repository?\""
check_reference_phrase standing-answers.md "at the end of its step, after any commit it makes or offers"
check_reference_phrase standing-answers.md "\`openspec-apply\` refuses to start until the person commits or reverts it"
check_member_phrase "openspec-archive" "after its commit has been made or offered"
check_member_phrase "openspec-walkthrough" "after the resumed run's stop report"
check_reference_phrase standing-answers.md "maps to a value other than \`ask\`"
check_reference_phrase standing-answers.md "uv run python -m tools.planning.preferences remember <key> <value>"
check_reference_phrase standing-answers.md "writes \`.agents/preferences.local.toml\`"
check_reference_phrase standing-answers.md "writes the tracked \`.agents/preferences.toml\` only where the person says the answer is for the repository"
check_reference_phrase standing-answers.md "leaves that edit uncommitted"
check_reference_phrase standing-answers.md "never offered where the value came from a standing answer"
remember_link="standing-answers.md#the-remember-offer"
for skill in openspec-archive openspec-walkthrough openspec-propose openspec-ship; do
  check_member_phrase "$skill" "(../../../.agents/skills/change-workflow/references/$remember_link)"
done
check_reference_phrase task-loop.md "(standing-answers.md#the-remember-offer)"
check_member_phrase "openspec-archive" "offers to remember each answer it asked for, as"
check_member_phrase "openspec-walkthrough" "offers to remember the commit answer, as"
check_member_phrase "openspec-propose" "offers to remember the commit answer, as"
check_member_phrase "openspec-ship" "offers to remember the commit answer, as"
check_reference_phrase task-loop.md "names the remember offer for \`run.scope-overflow\`"

# openspec-archive declares both of its standing answers -- the key, each value
# it accepts and what each does -- links the reference rather than repeating the
# lookup, and holds its commit to its own result. A link added goes into that
# commit, and the skill still always offers the links and the commit under `ask`.
for phrase in \
  "(../../../.agents/skills/change-workflow/references/standing-answers.md)" \
  "\`archive.spec-links\`" \
  "\`archive.commit\`" \
  "Under \`ask\`, offer to add those links" \
  "\`add\`: add the links without asking" \
  "\`skip\`: neither offer nor add them" \
  "\`ask\`, the default: offer the commit" \
  "\`commit\`: commit the archive's own result" \
  "covers the archive's own result only" \
  "never a push, a pull request, a merge, an amend or a rebase" \
  "never on \`main\`" \
  "resolve the key with \`--session=ask\`" \
  "A link added under \`ask\` on a yes, or under \`add\`, goes into the archive's own commit"; do
  check_member_phrase "openspec-archive" "$phrase"
done

# openspec-walkthrough declares its one standing answer, links the reference,
# holds the commit to its own edits, and asks the resume question alone under
# `commit`. Under `ask` it still offers the commit in the same question.
for phrase in \
  "(../../../.agents/skills/change-workflow/references/standing-answers.md)" \
  "\`walkthrough.commit\`" \
  "\`ask\`, the default: offer the commit" \
  "\`commit\`: commit the walkthrough's own edits" \
  "covers the walkthrough's own edits only" \
  "never a push, a pull request, a merge, an amend or a rebase" \
  "never on \`main\`" \
  "resolve the key with \`--session=ask\`" \
  "and print the record line it gives" \
  "Under \`commit\`, make it without asking, as \"Standing answers\" says, and print the record line" \
  "it asks the resume question alone, without a commit offer" \
  "what that \`openspec-update\` run wrote in the change folder for it"; do
  check_member_phrase "openspec-walkthrough" "$phrase"
done
check_member_phrase "openspec-apply" "given with its commit offer, or alone under a \`walkthrough.commit\` answer of \`commit\`"

# openspec-propose declares `propose.commit`, links the reference, and holds the
# commit to the change folder and the planning proposal it moved. openspec-ship
# declares no key of its own: its local commit of the proposed change is
# propose's result, so it reads the same key, makes the commit under `commit`
# and then stops as it does under `ask`, with no push, no pull request and no
# apply run locally.
for phrase in \
  "(../../../.agents/skills/change-workflow/references/standing-answers.md)" \
  "\`propose.commit\`" \
  "\`ask\`, the default: offer the commit" \
  "\`commit\`: commit the change folder locally, without a request" \
  "covers the change folder only" \
  "the removal of the planning proposal it moved" \
  "never a push, a pull request, a merge, an amend or a rebase" \
  "never on \`main\`" \
  "resolve the key with \`--session=ask\`" \
  "and print the record line it gives" \
  "commits only under a \`propose.commit\` answer of \`commit\`" \
  "Where another skill's run is reading this one, as \`openspec-ship\`'s does, that skill makes the commit" \
  "names the backlog edit as left uncommitted and offers its commit"; do
  check_member_phrase "openspec-propose" "$phrase"
done
check_reference_phrase next-step.md "at a \`supervised\` tier (\`strict\`), or at any other run level, it proposes locally and offers the commit, or makes it under \`propose.commit\`, and stops there"
# shellcheck disable=SC2016 # backticks are literal Markdown code spans in the phrase
check_reference_phrase next-step.md "Locally, after the commit offer -- at another level, or under a \"don't commit\" -- \`/opsx:refine <change>\`"
check_reference_phrase next-step.md "where a local run stopped at the archived branch, without GitHub or under a \"don't push\", no OpenSpec command follows: the push and the pull request are owed"
check_reference_phrase next-step.md "where it runs and the tier's level decide how far it goes"
check_reference_phrase next-step.md "Online, at a \`supervised\` tier (\`strict\`), the run stops where that level stops"
check_member_phrase "openspec-propose" "reads this key for its own local commit of the change it proposed where the tier's level is not \`unattended\`"
for phrase in \
  "(../../../.agents/skills/change-workflow/references/standing-answers.md)" \
  "(../../../.agents/skills/openspec-propose/SKILL.md#standing-answers)" \
  "\`propose.commit\`" \
  "declares no key of its own" \
  "covers the change folder only" \
  "never a push, a pull request, a merge, an amend or a rebase" \
  "never on \`main\`" \
  "Under \`commit\`, make that commit without asking and print the record line" \
  "then stop exactly as under \`ask\`" \
  "no push, no pull request and no \`openspec-apply\` run"; do
  check_member_phrase "openspec-ship" "$phrase"
done
ship_description_commit="$(frontmatter_block "$root/.agents/skills/openspec-ship/SKILL.md")"
grep -Fq -- "under \`propose.commit\`" <<<"$ship_description_commit" ||
  fail "openspec-ship's description does not say: under \`propose.commit\`"

# AGENTS.md's openspec block carries the next-step line: under suggest.mode
# aggressive an agent names one next command at the end of a plain reply and
# never acts on it. The grants paragraphs name the change's resolved grants,
# which a workflow's grants count toward and no flag or session value sets.
agents_openspec="$(openspec_block "$root/AGENTS.md" | sed 's/^[[:space:]]*> \{0,1\}//' | flatten)"
check_agents_openspec_phrase() {
  grep -Fq -- "$1" <<<"$agents_openspec" ||
    fail "AGENTS.md's openspec block does not name: $1"
}
check_agents_openspec_phrase "suggest.mode"
check_agents_openspec_phrase "aggressive"
check_agents_openspec_phrase "never acts on the suggestion"
check_agents_openspec_phrase "the change's resolved grants"
check_agents_openspec_phrase "no flag or session value"
# shellcheck disable=SC2016 # backticks are literal Markdown code spans in the phrase
check_agents_openspec_phrase "scope decision about work beyond the promise is answered by \`run.scope-overflow\` from \`unattended\` up, beside the grants"
if grep -Fq -- "the change's \`grants:\` names its class" <<<"$(flatten <"$root/AGENTS.md")"; then
  fail "AGENTS.md still says the change's grants: line alone names the accepted classes"
fi

# The change-workflow skill names the exceptions where it acts on them and
# refers to AGENTS.md's section for what they cover;
# tools/agents/consent_rules.py holds that it restates none of them.
# shellcheck disable=SC2016 # backticks are literal Markdown code spans in the phrase
check_workflow_phrase "or, locally, under an \`archive.commit\` answer of \`commit\` in the preferences file"
check_workflow_phrase "the local rule, the online default and the named exceptions, inside an implement run as outside one, each exactly as wide as that section states it."
check_root_phrase_absent .agents/skills/change-workflow/SKILL.md "covers commits only"
# A heavy check runs here when tools/dev/check-available.sh says this machine
# can run it; where it cannot, the skill proposes the exact command -- a manual
# workflow run, named generically -- and links the rule by its section.
# shellcheck disable=SC2016 # backticks are literal Markdown code spans in the phrase
check_root_phrase .agents/skills/change-workflow/SKILL.md '`gh workflow run <workflow> --ref <branch>`'
check_root_phrase .agents/skills/change-workflow/SKILL.md 'tools/dev/check-available.sh'
# shellcheck disable=SC2016 # backticks are literal Markdown code spans in the phrase
check_root_phrase .agents/skills/change-workflow/SKILL.md 'Who may start such a run, a manual one or one the label asks for, is stated in `AGENTS.md#commits-pushes-and-pull-requests`.'

# AGENTS.md names the exception's limits -- never on
# `main`, and an earlier "don't push" or "don't commit" still holds -- and
# what its start covers; tools/agents/consent_rules.py holds AGENTS.md to
# those statements, and to no copy elsewhere.
# The start covers the run's own commits outside the task loop as well as its
# push and its pull request, and no file narrows it to the push and the pull
# request alone.
for file in AGENTS.md CLAUDE.md .agents/skills/change-workflow/SKILL.md; do
  check_root_phrase_absent "$file" "the push and the pull request that one leaves out"
done
check_root_phrase_absent CLAUDE.md "which the implement loop's exception never covers"
# The exception lapses as the online default does, once the branch's pull
# request is merged or closed; the run checks before every push.
full_unattended_lapse="It lapses as the online default does, once the branch's pull request has been merged or closed: before every push the run checks that pull request, with \`gh pr list --head <branch> --state all\` or \`gh pr view\`, and where one was merged or closed it stops and asks rather than pushing."
check_agents_openspec_phrase "$full_unattended_lapse"
check_reference_phrase full-unattended.md "\`gh pr list --head <branch> --state all\`"
check_reference_phrase full-unattended.md "was merged or closed, the run stops and asks rather than pushing"
# Running tasks, step 3, names both ways a full-unattended run starts.
# shellcheck disable=SC2016 # backticks are literal Markdown code spans in the phrase
check_workflow_phrase "outside a \`full-unattended\` run, online from any source and locally where its start names it, whose start covers"
check_root_phrase_absent .agents/skills/change-workflow/SKILL.md "run started by name, whose start covers"
# None of the three says any longer that the level runs online only.
for file in AGENTS.md CLAUDE.md .agents/skills/change-workflow/SKILL.md; do
  check_root_phrase_absent "$file" "runs online only"
  check_root_phrase_absent "$file" "runs only in an online session"
done
# shellcheck disable=SC2016 # backticks are literal Markdown code spans in the phrase
check_root_phrase_absent AGENTS.md "and, online, running \`openspec-apply\` on it"

# --- Verify counts its own passes, checks only a delta after the first and
# --- stops at a cap: what is left becomes open decisions, not another round.
# shellcheck disable=SC2016 # backticks are literal Markdown code spans in the phrases
{
  check_member_phrase "openspec-verify" "uv run python -m tools.planning.status rounds openspec/changes/<name>"
  check_member_phrase "openspec-verify" "State the mode in the opening lines of the section"
  check_member_phrase "openspec-verify" "git diff --name-only <last commit>..HEAD"
  check_member_phrase "openspec-verify" "Carry forward, citing the newest earlier section, each earlier finding whose file the diff does not list"
  check_member_phrase "openspec-verify" "do not re-read a file the diff does not list for new findings"
  check_member_phrase "openspec-verify" "the \`final\` mode"
  check_member_phrase "openspec-verify" "record each CRITICAL still standing"
  check_member_phrase_absent "openspec-verify" "record each CRITICAL and WARNING still standing"
  check_member_phrase "openspec-verify" "with the scope \`verify\`"
  check_member_phrase "openspec-verify" "the status \`open\` whatever the change's \`decisions:\` setting"
  check_member_phrase "openspec-verify" "that the verify cap was reached"
  check_member_phrase "openspec-verify" "names \`openspec-walkthrough\` as the next step"
  check_member_phrase "openspec-verify" "uv run python -m tools.planning.decisions check openspec/changes/<name>"
  check_member_phrase "openspec-verify" "at the top of \`review.md\`, above every earlier section"
  check_member_phrase_absent "openspec-verify" "Read-only: fixes nothing itself"
  check_root_phrase docs/development/agent-tooling.md "counts its own passes with \`tools.planning.status rounds\`"
  check_root_phrase docs/development/agent-tooling.md "checks only what changed since the last pass"
  check_root_phrase_absent docs/development/agent-tooling.md "| Read-only check of tasks"
}

# --- What the capped pass records, what every pass grades, and what a run and
# --- a person do with the entries it leaves.
# shellcheck disable=SC2016 # backticks are literal Markdown code spans in the phrases
{
  check_member_phrase "openspec-verify" "A WARNING still standing is carried forward as a WARNING"
  check_member_phrase "openspec-verify" "which already names an entry or is a malformed log, which stays CRITICAL"
  check_member_phrase "openspec-verify" "reports no CRITICAL for them"
  check_member_phrase_absent "openspec-verify" "turning each CRITICAL and WARNING left"
  check_member_phrase "openspec-verify" "A finding an existing \`verify\` entry in \`decisions.md\` already records, whatever its status, carries forward as that entry"
  check_member_phrase "openspec-verify" "no new entry and no CRITICAL"
  check_member_phrase "openspec-verify" "an \`accepted\` one is not reported again"
  check_member_phrase "openspec-verify" "Every pass, \`delta\` and \`final\` included, grades the affected documents as a first pass does"
  check_member_phrase "openspec-verify" "repair the entries this pass wrote"
  check_member_phrase "openspec-verify" "report anything still failing as CRITICAL"
  check_member_phrase "openspec-verify" "\`openspec-walkthrough\` after a \`final\` pass that recorded entries"
  check_reference_phrase full-unattended.md "or when verify recorded entries at its cap"
  check_reference_phrase full-unattended.md "commits those \`decisions.md\` entries on the change branch as a record, by path"
  check_reference_phrase full-unattended.md "leaving verify's own \`review.md\` section uncommitted"
  check_reference_phrase full-unattended.md "the stop report names the entries and \`openspec-walkthrough\`"
  # The steps after verify hold only for a verify with no CRITICAL and no entry at its cap.
  check_reference_phrase full-unattended.md "reports no CRITICAL finding and recorded no entry at its cap, the run does these in order"
  check_reference_phrase full-unattended.md "a verify that recorded entries at its cap is the case \"When no pull request is opened\" covers"
  check_root_phrase_absent .agents/skills/change-workflow/references/full-unattended.md "nothing to commit here but the \`decisions.md\` entries verify recorded at its cap"
  check_root_phrase .agents/skills/change-workflow/references/full-unattended.md "because a decision is open, it carries no proof"
  # A delta or final pass grades documents against the base a first pass uses.
  # The phrase stays inside one variant's lines: the raw skill carries the
  # markers between the sentence's shared start and its variant.
  check_member_phrase "openspec-verify" "first pass uses (check 3), a stacked change's top layer included (its first commit)"
  check_member_phrase_absent "openspec-verify" "running the document lister against the base branch"
  check_root_phrase docs/development/agent-tooling.md "against the base a first pass uses (check 3)."
  check_root_phrase docs/development/agent-tooling.md "On a stacked change the top layer is included (its first commit)."
  check_root_phrase_absent docs/development/agent-tooling.md "running the document lister against the base branch"
  check_member_phrase "openspec-walkthrough" "decisions scoped \`verify\`, which \`openspec-verify\` records at its cap"
  check_member_phrase "openspec-walkthrough" "for a \`verify\` entry, \`accepted\` lets the change archive with the finding as it stands"
  check_member_phrase "openspec-walkthrough" "\`changed\` adds a task, through \`openspec-update\`, that fixes it"
  check_root_phrase docs/development/agent-tooling.md "records only the CRITICAL findings still standing as \`open\` decisions"
  check_root_phrase docs/development/agent-tooling.md "carries each WARNING forward as a WARNING"
  check_root_phrase docs/development/agent-tooling.md "grades the affected documents on every pass"
  check_root_phrase docs/development/agent-tooling.md "each local branch but the checked-out one, which the working tree covers"
  check_root_phrase docs/development/agent-tooling.md "where \`tasks.md\` is missing, holds no task, or has an unticked task"
  check_root_phrase docs/development/agent-tooling.md "holds back its pull request at the cap"
}

# --- Proposing a change shows the report of changes left open, first, and
# --- goes on whatever it lists.
# shellcheck disable=SC2016 # backticks are literal Markdown code spans in the phrases
{
  check_member_phrase "openspec-propose" "runs \`make openspec-status\` before it writes a change"
  check_member_phrase "openspec-propose" "name each in one line with its state, then go on"
  check_member_phrase "openspec-propose" "never refuses or asks because of the report"
  check_root_phrase docs/development/agent-tooling.md "\`make openspec-status\`"
  check_root_phrase docs/development/agent-tooling.md "uv run python -m tools.planning.status report"
  check_root_phrase docs/development/agent-tooling.md "uv run python -m tools.planning.status rounds openspec/changes/<name>"
}

# --- The task loop reads the repository's overlay: its project stops, recorded
# --- and strict paths and an unplanned edit to the overlay are hard stops, and
# --- its checks run beside a task's Validate:.
# shellcheck disable=SC2016 # backticks are literal Markdown code spans in the phrases
{
  check_reference_phrase task-loop.md 'a diff touching a path that a `[[stops]]` entry of `.agents/project.toml` names in its `paths`'
  check_reference_phrase task-loop.md 'A project stop is grantable only through the class its `grant` names'
  check_reference_phrase task-loop.md 'a stop without a `grant` is never grantable'
  check_reference_phrase task-loop.md 'A stop without `paths` is judged rather than matched'
  check_reference_phrase task-loop.md 'where the change'"'"'s resolved grants name that class'
  check_reference_phrase task-loop.md 'a diff touching a path under `[paths].recorded` in `.agents/project.toml` is covered by the recorded-contract stop'
  check_reference_phrase task-loop.md 'an edit to it or a re-baseline of it that the task list never planned is that stop'
  check_reference_phrase task-loop.md 'the first-golden case above applies to it too'
  check_reference_phrase task-loop.md 'on a change not on the `strict` schema, a diff touching a path under `[paths].strict` in `.agents/project.toml`'
  check_reference_phrase task-loop.md 'planning missed the strict schema, and no grant covers this stop'
  check_reference_phrase task-loop.md 'an edit to `.agents/project.toml` that the task list never planned: no grant covers this stop, whatever the change'"'"'s `grants:` line names'
  check_reference_phrase task-loop.md 'an open `batch` finding, a project stop without a `grant`, the strict-path stop and an unplanned edit to `.agents/project.toml` -- are never grantable'
  check_reference_phrase task-loop.md 'uv run python -m tools.agents.project_overlay match <path>...'
  check_reference_phrase task-loop.md "run each matched \`check\` line's commands beside \`Validate:\`"
  check_reference_phrase task-loop.md 'Read the `stop`, `recorded` and `strict` lines of that output against the hard stops above'
  check_reference_phrase task-loop.md 'A `judged` stop is weighed against the diff by its `why`, and it stands as the stop when the diff does what it names'
  check_reference_phrase task-loop.md 'A command that cannot run is recorded there as not run, with the reason, and is never reported as passed'
  check_reference_phrase task-loop.md 'A check that was not run, and whose `ci` is not `true` in `.agents/project.toml` (absent included), is owed to a local run, and the stop report names it'
  check_reference_phrase task-loop.md 'every overlay check a run could not run, and each check it did not run whose `ci` is not `true`, owed to a local run, by task and command'
  check_reference_phrase task-loop.md 'the change'"'"'s own documents, the overlay'"'"'s `[review].priorities` and `[paths].generated`, as `.agents/project.toml` gives them'
}

# --- Propose picks strict for a strict path, refuses a tier the person named on
# --- another schema, and lets a default tier yield; ship says the same of its
# --- default tier.
# shellcheck disable=SC2016 # backticks are literal Markdown code spans in the phrases
{
  check_member_phrase 'openspec-propose' 'uv run python -m tools.agents.project_overlay match <path>...'
  check_member_phrase 'openspec-propose' '`[paths].strict` in `.agents/project.toml`'
  check_member_phrase 'openspec-propose' 'naming the path that decided it'
  check_member_phrase 'openspec-propose' 'A non-zero exit stops the run with nothing written'
  check_member_phrase 'openspec-propose' 'A tier the person passed with `--workflow=<tier>` whose schema is not `strict` is refused, naming the path, with nothing written'
  check_member_phrase 'openspec-propose' 'A tier a caller applied as its own default -- `openspec-ship` without `--workflow`, or a `/plan:*` command -- yields'
  check_member_phrase 'openspec-propose' 'the change is created on `strict` with no `workflow:` line'
  check_member_phrase 'openspec-ship' '`[paths].strict` in `.agents/project.toml`'
  check_member_phrase 'openspec-ship' 'yields the default tier to `strict`'
  check_member_phrase 'openspec-ship' 'the report names the path that decided it'
  check_member_phrase 'openspec-ship' 'The run level is then the `strict` schema'"'"'s, `supervised`, unless the person stated a level, which applies as above'
  check_member_phrase 'openspec-ship' 'with no `workflow:` line'
  check_member_phrase 'openspec-ship' 'A `--decisions=<value>` the person passed is dropped with the tier, since `workflow write` does not run, and the report says so'
  check_member_phrase 'openspec-ship' 'stops the run here, before the checks below'
  check_member_phrase 'openspec-propose' 'a `--decisions=<value>` a caller passed is dropped with them, since `workflow write` does not run'
  check_member_phrase 'openspec-propose' 'over every task'"'"'s `Change:` paths'
  check_member_phrase 'openspec-propose' 'stop before any hand-off, `openspec-ship`'"'"'s included, and report the path'
  check_member_phrase 'openspec-propose' 'Do not recreate the change'
}

# --- The task review adds the overlay's review priorities after its own order,
# --- and reports a hand edit under its generated paths as a boundary violation
# --- The reviewer reads the overlay through the main conversation.
# shellcheck disable=SC2016 # backticks are literal Markdown code spans in the phrases
{
  check_reference_phrase task-review.md '`[review].priorities` in `.agents/project.toml`, after items 1 to 8, in the order the file lists them'
  check_reference_phrase task-review.md 'a hand edit under `[paths].generated` in `.agents/project.toml`, or a second implementation'
  check_reference_phrase task-review.md 'the overlay'"'"'s `[review].priorities` and `[paths].generated`, as `.agents/project.toml` gives them'
}

echo 'OpenSpec skill family contract passed.'
