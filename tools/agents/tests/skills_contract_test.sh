#!/usr/bin/env bash
# The multi-harness skill contract. Checks the real .agents/skills/ tree and
# the adapters generated from it (.claude/skills/, .claude/commands/opsx/ and
# the opsx-* prompts in .github/prompts/), then proves the generator's
# pointer adapter form, its command and prompt form, its orphan removal, its
# --check mode and its idempotency against fixtures in an isolated scratch
# directory, so nothing here ever mutates the real, committed adapters.
set -euo pipefail

# Runs standalone (make agents-check) as well as under a test runner that
# sets TEST_SRCDIR/TEST_WORKSPACE. Standalone, the root is derived from this
# script's own location and the scratch directory is a temporary one this
# script removes on exit -- the real committed adapters are never mutated
# either way.
if [[ -n "${TEST_SRCDIR:-}" && -n "${TEST_WORKSPACE:-}" ]]; then
  root="$TEST_SRCDIR/$TEST_WORKSPACE"
else
  script_source="$(readlink -f -- "${BASH_SOURCE[0]}")"
  root="$(cd -- "$(dirname -- "$script_source")/../../.." && pwd)"
fi
if [[ -z "${TEST_TMPDIR:-}" ]]; then
  TEST_TMPDIR="$(mktemp -d)"
  trap 'rm -rf "$TEST_TMPDIR"' EXIT
fi

fail() {
  echo "FAIL: $1" >&2
  exit 1
}

agents_skills="$root/.agents/skills"
claude_skills="$root/.claude/skills"
generator="$root/tools/agents/generate-claude-adapters.sh"
fixture_dir="$root/tools/agents/tests/fixture/agents-skills"
shellcheck_list="$root/tools/quality/shell-scripts.txt"

frontmatter_field() {
  local field="$1" file="$2"
  awk -v field="$field" '
    /^---$/ { delim++; next }
    delim == 1 && $0 ~ "^" field ":" {
      sub("^" field ": ?", "")
      print
      exit
    }
    delim >= 2 { exit }
  ' "$file"
}

# --- 1, 2, 3: frontmatter validity, name/directory match, no duplicate name.
all_names=()
for skill_dir in "$agents_skills"/*/; do
  [[ -d "$skill_dir" ]] || continue
  dir_name="$(basename "$skill_dir")"
  skill_md="$skill_dir/SKILL.md"
  [[ -f "$skill_md" ]] || fail "$dir_name has no SKILL.md"

  fm_name="$(frontmatter_field name "$skill_md")"
  fm_description="$(frontmatter_field description "$skill_md")"
  [[ -n "$fm_name" ]] || fail "$dir_name/SKILL.md has no frontmatter name"
  [[ -n "$fm_description" ]] || fail "$dir_name/SKILL.md has no frontmatter description"
  [[ "$fm_name" =~ ^[a-z0-9]+(-[a-z0-9]+)*$ ]] || fail "$dir_name/SKILL.md's name is not lowercase-with-hyphens: $fm_name"
  [[ "${#fm_name}" -le 64 ]] || fail "$dir_name/SKILL.md's name exceeds 64 characters"
  [[ "${#fm_description}" -le 1024 ]] || fail "$dir_name/SKILL.md's description exceeds 1024 characters"
  [[ "$fm_name" == "$dir_name" ]] || fail "$dir_name/SKILL.md's frontmatter name ($fm_name) does not match its directory"
  # A model is a fact .agents/models.toml defines: the canonical skill names
  # its role in metadata.role, and the generator writes the model and the
  # effort into the Claude adapters alone.
  for derived in model effort; do
    [[ -z "$(frontmatter_field "$derived" "$skill_md")" ]] ||
      fail "$dir_name/SKILL.md sets $derived:; name the step's metadata.role and run make agents instead"
  done

  all_names+=("$fm_name")
done
mapfile -t duplicate_names < <(printf '%s\n' "${all_names[@]}" | sort | uniq -d)
[[ "${#duplicate_names[@]}" -eq 0 ]] || fail "duplicate skill name(s): ${duplicate_names[*]}"

# --- 3a: every skill names the module that owns it, in its frontmatter's
# `metadata.module`, so the scaffold can prune the skills of a module that is
# switched off. A member of the OpenSpec family belongs to the openspec
# module. Where the scaffold's module manifests exist, the module must be one
# of them.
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
module_manifests="$root/tools/scaffold/modules"
for skill_dir in "$agents_skills"/*/; do
  [[ -d "$skill_dir" ]] || continue
  dir_name="$(basename "$skill_dir")"
  module="$(metadata_field module "$skill_dir/SKILL.md")"
  [[ "$module" =~ ^[a-z][a-z0-9-]*$ ]] ||
    fail "$dir_name/SKILL.md has no metadata.module naming the module that owns it"
  if [[ -d "$module_manifests" ]]; then
    [[ -f "$module_manifests/$module.toml" ]] ||
      fail "$dir_name/SKILL.md names metadata.module $module, which has no manifest under tools/scaffold/modules/"
  fi
  if [[ "$(metadata_field family "$skill_dir/SKILL.md")" == "openspec" ]]; then
    [[ "$module" == "openspec" ]] ||
      fail "$dir_name/SKILL.md is an OpenSpec family member owned by module $module, not openspec"
  fi
done

# --- 4: a skill that ships a shell script must have it under ShellCheck.
# A skill file is an instruction to an agent; a script arriving alongside one
# has to be visible in review and linted like every other script here, not
# carried along unnoticed. See docs/development/agent-tooling.md.
while IFS= read -r script; do
  [[ -n "$script" ]] || continue
  relative="${script#"$agents_skills"/}"
  grep -Fq ".agents/skills/$relative" "$shellcheck_list" ||
    grep -Fq '.agents/skills/*/*.sh' "$shellcheck_list" ||
    fail ".agents/skills/$relative is not covered by the lint-shell list, tools/quality/shell-scripts.txt"
done < <(find "$agents_skills" -name '*.sh' ! -type d)

# --- 5: a sibling reference file must be linked with a path that resolves
# from both trees. .agents/skills/<name>/ and .claude/skills/<name>/ sit at
# the same depth, so ../../../.agents/skills/<name>/<file> means the same file
# from either one. A bare relative link like (references/rationale.md) would
# resolve only from .agents/ and dangle for Claude Code, whose adapter is a
# pointer rather than a copy -- this is the check that makes the pointer form
# safe for multi-file skills.
#
# Taken as a function of the skills root, so --- 10 below can run it over an
# isolated fixture root too and prove both directions -- a real failure here
# must never escape into the rest of this test, which is why each fixture
# proof runs it in a subshell rather than calling it inline.
check_sibling_links() {
  local skills_root="$1" skill_dir dir_name skill_md target relative
  for skill_dir in "$skills_root"/*/; do
    [[ -d "$skill_dir" ]] || continue
    dir_name="$(basename "$skill_dir")"
    skill_md="$skill_dir/SKILL.md"
    # Not `-type f`: a skills root here may be a tree of
    # symlinks, which `-type f` does not match.
    [[ "$(find "$skill_dir" ! -type d | wc -l)" -gt 1 ]] || continue

    while IFS= read -r target; do
      [[ -n "$target" ]] || continue
      case "$target" in
        http*|"#"*|mailto:*) continue ;;
        ../../../.agents/skills/*) continue ;;
      esac
      fail "$dir_name/SKILL.md links '$target' with a path that only resolves from .agents/; use ../../../.agents/skills/$dir_name/<file>"
    done < <(grep -oE '\]\([^)]+\)' "$skill_md" | sed -E 's/^\]\(//; s/\)$//')

    # Every such link must name a file that exists. A trailing #fragment is
    # a heading within that file, not part of its path, so it is stripped
    # before the existence check -- a link naming a real file with a
    # fragment must pass, not be mistaken for a literal path ending in
    # "#fragment" that can never exist.
    while IFS= read -r target; do
      [[ -n "$target" ]] || continue
      relative="${target#../../../.agents/skills/}"
      relative="${relative%%#*}"
      [[ -e "$skills_root/$relative" ]] ||
        fail "$dir_name/SKILL.md links a missing file: $target"
    done < <(grep -oE '\]\(\.\./\.\./\.\./\.agents/skills/[^)]+\)' "$skill_md" | sed -E 's/^\]\(//; s/\)$//')
  done
}

check_sibling_links "$agents_skills"

# --- 6: .claude/skills/ mirrors .agents/skills/, as a pointer in every case.
# A skill is defined once, in .agents/; .claude/ never carries a second copy.
for skill_dir in "$agents_skills"/*/; do
  [[ -d "$skill_dir" ]] || continue
  dir_name="$(basename "$skill_dir")"
  claude_skill_md="$claude_skills/$dir_name/SKILL.md"
  [[ -f "$claude_skill_md" ]] || fail "$dir_name has no .claude/skills mirror"
  grep -Fq "@../../../.agents/skills/$dir_name/SKILL.md" "$claude_skill_md" ||
    fail "$dir_name's Claude adapter does not point back at the canonical skill"

  adapter_files="$(find "$claude_skills/$dir_name" ! -type d | wc -l)"
  [[ "$adapter_files" -eq 1 ]] ||
    fail "$dir_name's Claude adapter holds $adapter_files files; it must be a single pointer SKILL.md, not a copy"
done

# --- 7: the generator reproduces the committed adapters exactly
# (idempotency and byte-identical output, proven together). First on a
# scratch copy: copy the real .agents/skills into a scratch directory,
# generate into scratch directories, and diff against the committed trees.
# Then through --check itself, the form `make agents-check` runs.
scratch_agents="$TEST_TMPDIR/agents-skills"
scratch_claude="$TEST_TMPDIR/claude-skills-regenerated"
scratch_commands="$TEST_TMPDIR/claude-commands-regenerated"
scratch_prompts="$TEST_TMPDIR/github-prompts-regenerated"
cp -r "$agents_skills" "$scratch_agents"
bash "$generator" --agents-dir "$scratch_agents" --claude-dir "$scratch_claude" \
  --commands-dir "$scratch_commands" --prompts-dir "$scratch_prompts" >/dev/null
diff -rq "$scratch_claude" "$claude_skills" >/dev/null ||
  fail "generate-claude-adapters.sh does not reproduce the committed .claude/skills/ tree"
check_output="$(bash "$generator" --check 2>&1)" ||
  fail "generate-claude-adapters.sh --check reports the committed adapters stale: $check_output"

# --- 8: fixture proof that both a single-file and a multi-file skill get the
# same pointer form, in an isolated scratch directory that never touches the
# real trees.
scratch_fixture_out="$TEST_TMPDIR/fixture-claude-skills"
scratch_fixture_commands="$TEST_TMPDIR/fixture-claude-commands-8"
scratch_fixture_prompts="$TEST_TMPDIR/fixture-github-prompts-8"
bash "$generator" --agents-dir "$fixture_dir" --claude-dir "$scratch_fixture_out" \
  --commands-dir "$scratch_fixture_commands" --prompts-dir "$scratch_fixture_prompts" >/dev/null
grep -Fq '@../../../.agents/skills/fixture-single-file/SKILL.md' \
  "$scratch_fixture_out/fixture-single-file/SKILL.md" ||
  fail "fixture-single-file did not get a pointer adapter"
grep -Fq '@../../../.agents/skills/fixture-multi-file/SKILL.md' \
  "$scratch_fixture_out/fixture-multi-file/SKILL.md" ||
  fail "fixture-multi-file did not get a pointer adapter"
# The reference file must stay behind: copying it is exactly the duplication
# the pointer form exists to avoid.
[[ ! -e "$scratch_fixture_out/fixture-multi-file/REFERENCE.md" ]] ||
  fail "fixture-multi-file's adapter copied its reference file instead of pointing at it"

# --- 8b: a skill naming metadata.role gets its role's model and effort from
# the registry's default profile, an unknown role fails the run, and a
# registry edit leaves the adapters stale until they are regenerated.
role_src="$TEST_TMPDIR/role-agents-skills"
role_out="$TEST_TMPDIR/role-claude-skills"
role_commands="$TEST_TMPDIR/role-claude-commands"
role_prompts="$TEST_TMPDIR/role-github-prompts"
role_registry="$TEST_TMPDIR/role-models.toml"
mkdir -p "$role_src/fixture-role"
printf -- '---\nname: fixture-role\ndescription: "Fixture skill. Use when testing roles."\nmetadata:\n  module: agents\n  role: explore\n---\n\n# Fixture\n' \
  >"$role_src/fixture-role/SKILL.md"
cp "$root/.agents/models.toml" "$role_registry"
role_args=(--agents-dir "$role_src" --claude-dir "$role_out" --commands-dir "$role_commands" --prompts-dir "$role_prompts" --registry "$role_registry")
bash "$generator" "${role_args[@]}" >/dev/null
expected_lines="$(python3 -I "$root/tools/agents/step_models.py" frontmatter --registry "$role_registry" --harness claude --role explore)"
[[ "$(sed -n '7,8p' "$role_out/fixture-role/SKILL.md")" == "$expected_lines" ]] ||
  fail "a skill naming metadata.role did not get its role's model and effort before the closing delimiter"
sed -i 's/^default_profile = .*/default_profile = "best"/' "$role_registry"
bash "$generator" --check "${role_args[@]}" >/dev/null 2>&1 &&
  fail "generate-claude-adapters.sh --check did not report adapters stale after a registry edit"
sed -i 's/  role: explore/  role: deploy/' "$role_src/fixture-role/SKILL.md"
bash "$generator" "${role_args[@]}" >/dev/null 2>&1 &&
  fail "generate-claude-adapters.sh accepted a role the registry cannot resolve"

# --- 8c: the generator owns the three ANTHROPIC_DEFAULT_*_MODEL keys of a
# settings file. A registry avoiding claude-opus-5-5 pins the opus alias to
# claude-opus-5 under env, keeping every other key; the pin survives a second
# run and a sync-style rewrite; --check names a hand-edited pin, and only with
# --settings; a local override warns without changing the exit status; and the
# adapters keep their alias. Every file lives in TEST_TMPDIR, and
# CLAUDE_CONFIG_DIR names an empty directory, so the person's own user settings
# are never read. The committed settings carry no pin.
export CLAUDE_CONFIG_DIR="$TEST_TMPDIR/claude-config"
mkdir -p "$CLAUDE_CONFIG_DIR"
pin_src="$TEST_TMPDIR/pin-agents-skills"
pin_out="$TEST_TMPDIR/pin-claude-skills"
pin_commands="$TEST_TMPDIR/pin-claude-commands"
pin_prompts="$TEST_TMPDIR/pin-github-prompts"
pin_registry="$TEST_TMPDIR/pin-models.toml"
pin_dir="$TEST_TMPDIR/pin-settings-dir"
pin_settings="$pin_dir/settings.json"
mkdir -p "$pin_src/fixture-pin" "$pin_dir"
# The role `explore` is opus in the best profile, which the fixture registry
# makes its default, so the pin is what the opus alias resolves to.
printf -- '---\nname: fixture-pin\ndescription: "Fixture skill. Use when testing pins."\nmetadata:\n  module: agents\n  role: explore\n---\n\n# Fixture\n' \
  >"$pin_src/fixture-pin/SKILL.md"
cp "$root/.agents/models.toml" "$pin_registry"
sed -i 's/^avoid = \[\]/avoid = ["claude-opus-5-5"]/' "$pin_registry"
sed -i 's/^default_profile = .*/default_profile = "best"/' "$pin_registry"
grep -Fqx 'avoid = ["claude-opus-5-5"]' "$pin_registry" ||
  fail "the fixture registry does not avoid claude-opus-5-5"
cat >"$pin_settings" <<'JSON'
{
  "env": {
    "OTHER": "kept"
  },
  "hooks": {
    "SessionStart": [
      {
        "hooks": [
          {
            "type": "command",
            "command": "true"
          }
        ]
      }
    ]
  },
  "permissions": {
    "allow": [
      "Bash(make:*)"
    ]
  }
}
JSON
pin_args=(--agents-dir "$pin_src" --claude-dir "$pin_out" --commands-dir "$pin_commands" --prompts-dir "$pin_prompts" --registry "$pin_registry" --settings "$pin_settings")

# settings_is_pinned <file>: exits 0 only when the file is exactly the fixture
# settings with the opus pin added under env -- every other key unchanged.
settings_is_pinned() {
  python3 -I -c '
import json, sys
with open(sys.argv[1], encoding="utf-8") as handle:
    settings = json.load(handle)
expected = {
    "env": {"OTHER": "kept", "ANTHROPIC_DEFAULT_OPUS_MODEL": "claude-opus-5"},
    "hooks": {"SessionStart": [{"hooks": [{"type": "command", "command": "true"}]}]},
    "permissions": {"allow": ["Bash(make:*)"]},
}
if settings != expected:
    sys.exit(f"settings are {settings!r}, expected {expected!r}")
' "$1"
}

bash "$generator" "${pin_args[@]}" >/dev/null
settings_is_pinned "$pin_settings" || fail "the generator did not pin ANTHROPIC_DEFAULT_OPUS_MODEL in the fixture settings"
cp "$pin_settings" "$TEST_TMPDIR/pin-settings.first"
expected_pin_lines="$(python3 -I "$root/tools/agents/step_models.py" frontmatter --registry "$pin_registry" --harness claude --role explore)"
[[ "$(sed -n '7,8p' "$pin_out/fixture-pin/SKILL.md")" == "$expected_pin_lines" ]] ||
  fail "a pinned registry changed the adapter's model line from its alias"
grep -Fqx "model: opus" "$pin_out/fixture-pin/SKILL.md" ||
  fail "the adapter of an avoided alias does not keep its alias in model:"


# A hand-edited pin is reported by --check, which writes nothing.
sed -i 's/"ANTHROPIC_DEFAULT_OPUS_MODEL": "claude-opus-5"/"ANTHROPIC_DEFAULT_OPUS_MODEL": "claude-opus-4-7"/' "$pin_settings"
grep -Fq '"ANTHROPIC_DEFAULT_OPUS_MODEL": "claude-opus-4-7"' "$pin_settings" ||
  fail "the hand edit of the pin did not apply"
output="$(bash "$generator" --check "${pin_args[@]}" 2>&1)" &&
  fail "--check accepted a hand-edited pin"
grep -Fq "$pin_settings: ANTHROPIC_DEFAULT_OPUS_MODEL" <<<"$output" ||
  fail "--check did not name the settings file and the hand-edited pin: $output"
grep -Fq '"ANTHROPIC_DEFAULT_OPUS_MODEL": "claude-opus-4-7"' "$pin_settings" ||
  fail "--check rewrote the settings; it must write nothing"
# Without --settings a fixture run never reads the settings, so the same
# hand edit is not its finding.
bash "$generator" --check --agents-dir "$pin_src" --claude-dir "$pin_out" \
  --commands-dir "$pin_commands" --prompts-dir "$pin_prompts" --registry "$pin_registry" >/dev/null 2>&1 ||
  fail "a fixture run without --settings read the settings file"
cp "$TEST_TMPDIR/pin-settings.first" "$pin_settings"
bash "$generator" --check "${pin_args[@]}" >/dev/null 2>&1 ||
  fail "--check reports the settings after they were restored"

# A local override is warned about, and the exit status stays 0.
printf '{\n  "env": {\n    "ANTHROPIC_DEFAULT_OPUS_MODEL": "claude-opus-5-5"\n  }\n}\n' >"$pin_dir/settings.local.json"
output="$(bash "$generator" --check "${pin_args[@]}" 2>&1)" ||
  fail "--check failed on a local override, which must only warn: $output"
grep -Fq 'warning:' <<<"$output" ||
  fail "--check did not warn about a local override: $output"
rm "$pin_dir/settings.local.json"

# A settings file the command cannot read fails both runs, with no finding
# line to hide behind, and is left as it was.
printf 'not json\n' >"$TEST_TMPDIR/pin-broken.json"
broken_args=("${pin_args[@]:0:10}" --settings "$TEST_TMPDIR/pin-broken.json")
bash "$generator" --check "${broken_args[@]}" >/dev/null 2>&1 &&
  fail "--check accepted a settings file that is not JSON"
bash "$generator" "${broken_args[@]}" >/dev/null 2>&1 &&
  fail "the generator accepted a settings file that is not JSON"
[[ "$(cat "$TEST_TMPDIR/pin-broken.json")" == "not json" ]] ||
  fail "the generator rewrote a settings file it could not read"

# The committed settings carry no pin, and the committed adapters keep their
# alias (section 7 proves they reproduce exactly).
! grep -Fq 'ANTHROPIC_DEFAULT_' "$root/.claude/settings.json" ||
  fail ".claude/settings.json carries an ANTHROPIC_DEFAULT_ pin, which the committed registry does not avoid"

# --- 9: the generator removes an orphaned adapter.
scratch_fixture_src="$TEST_TMPDIR/fixture-agents-skills"
cp -r "$fixture_dir" "$scratch_fixture_src"
rm -rf "$scratch_fixture_src/fixture-single-file"
bash "$generator" --agents-dir "$scratch_fixture_src" --claude-dir "$scratch_fixture_out" \
  --commands-dir "$scratch_fixture_commands" --prompts-dir "$scratch_fixture_prompts" >/dev/null
[[ ! -d "$scratch_fixture_out/fixture-single-file" ]] ||
  fail "generate-claude-adapters.sh did not remove the orphaned fixture-single-file adapter"

# --- 10: a sibling link carrying a #fragment resolves by file, the fragment
# stripped before the existence check -- proven in both directions on
# isolated fixture roots (each wraps its one skill directory in a parent
# directory, so check_sibling_links's "$skills_root"/*/ glob sees only it).
# Every call runs in a subshell: check_sibling_links calls fail(), whose
# exit 1 must stay inside that subshell rather than end this whole test.
if ! (check_sibling_links "$fixture_dir/anchor-pass") >/dev/null 2>&1; then
  fail "check_sibling_links rejected a sibling link whose target file exists, once its #fragment is stripped"
fi
if (check_sibling_links "$fixture_dir/anchor-missing") >/dev/null 2>&1; then
  fail "check_sibling_links accepted a #fragment sibling link to a file that does not exist"
fi
if (check_sibling_links "$fixture_dir/anchor-bare") >/dev/null 2>&1; then
  fail "check_sibling_links accepted a bare sibling link with no ../../../.agents/skills/ prefix"
fi

# --- 11: a reference file links relative to its own directory. Reference
# files are never copied to .claude/ -- only SKILL.md has a pointer adapter
# there -- so the ../../../.agents/skills/ form --- 5 requires of SKILL.md is
# wrong in them: from .agents/skills/<name>/references/ it names
# .agents/.agents/skills/, which does not exist. A reference file writes
# ../SKILL.md, a sibling such as NOTICE.md, or
# ../../<other>/references/<file>.md instead. Every relative Markdown link in
# .agents/skills/*/references/*.md must resolve from that file's own
# directory to a file that exists, and must stay inside the skills root: a
# skill is read as instruction, and a repository document is named as a
# backticked path, never linked. A #fragment is stripped first, as in --- 5.
#
# Fenced code blocks and inline code spans are skipped: a template fenced in
# a reference file is copied into another document, so its links resolve
# from there, not from here. Paths are normalized lexically (realpath -s),
# never through a symlink, so a tree of symlinks is judged by
# its own layout. Every violation is reported before the one fail() call,
# so a run lists all of them at once.
check_reference_links() {
  local skills_root="$1" normalized_root ref ref_dir target path resolved
  local violations=0
  normalized_root="$(realpath -m -s -- "$skills_root")"
  for ref in "$skills_root"/*/references/*.md; do
    [[ -e "$ref" ]] || continue
    ref_dir="$(dirname -- "$ref")"
    while IFS= read -r target; do
      # A link may carry a title after its path: (file.md "Title").
      path="${target%% *}"
      path="${path#<}"
      path="${path%>}"
      case "$path" in
        http:* | https:* | mailto:* | "#"* | "") continue ;;
      esac
      path="${path%%#*}"
      resolved="$(realpath -m -s -- "$ref_dir/$path")"
      if [[ "$path" == ../../../.agents/skills/* ]]; then
        echo "FAIL: ${ref#"$skills_root"/} links '$target' in SKILL.md's ../../../.agents/skills/ form, which from references/ names .agents/.agents/skills/; link relative to references/, as ../SKILL.md or ../../<other>/references/<file>.md" >&2
        violations=$((violations + 1))
      elif [[ "$resolved" != "$normalized_root"/* ]]; then
        echo "FAIL: ${ref#"$skills_root"/} links '$target', which resolves outside the skills root; link relative to references/, as ../SKILL.md or ../../<other>/references/<file>.md" >&2
        violations=$((violations + 1))
      elif [[ ! -e "$resolved" ]]; then
        echo "FAIL: ${ref#"$skills_root"/} links a missing file: '$target', resolved from references/; link relative to references/, as ../SKILL.md or ../../<other>/references/<file>.md" >&2
        violations=$((violations + 1))
      fi
    done < <(awk '
      /^[[:space:]]*(```|~~~)/ { fenced = !fenced; next }
      fenced { next }
      {
        line = $0
        gsub(/`[^`]*`/, "", line)
        while (match(line, /\]\([^)]+\)/)) {
          print substr(line, RSTART + 2, RLENGTH - 3)
          line = substr(line, RSTART + RLENGTH)
        }
      }
    ' "$ref")
  done
  [[ "$violations" -eq 0 ]] ||
    fail "$violations reference-file link(s) do not resolve from their own directory inside the skills root"
}

# Proven on isolated fixture roots first, in subshells as in --- 10, then
# run over the real tree.
if ! (check_reference_links "$fixture_dir/refs-pass") >/dev/null 2>&1; then
  fail "check_reference_links rejected reference-file links that resolve from their own directory"
fi
if (check_reference_links "$fixture_dir/refs-missing") >/dev/null 2>&1; then
  fail "check_reference_links accepted a reference-file link to a file that does not exist"
fi
if (check_reference_links "$fixture_dir/refs-sibling-form") >/dev/null 2>&1; then
  fail "check_reference_links accepted a reference file linking in SKILL.md's ../../../.agents/skills/ form"
fi
if (check_reference_links "$fixture_dir/refs-escape/skills") >/dev/null 2>&1; then
  fail "check_reference_links accepted a reference-file link that resolves outside the skills root"
fi
check_reference_links "$agents_skills"

# --- 12: an OpenSpec family member gets a /opsx: command and an opsx-
# prompt, in exactly the committed form, and nothing else does. The
# description is the member's metadata.short-description, verbatim, or its
# own description where it has none.
fixture_commands="$TEST_TMPDIR/fixture-commands"
fixture_prompts="$TEST_TMPDIR/fixture-prompts"
fixture_skills="$TEST_TMPDIR/fixture-claude-skills-12"
generate_fixture() {
  bash "$generator" --agents-dir "$1" --claude-dir "$fixture_skills" \
    --commands-dir "$fixture_commands" --prompts-dir "$fixture_prompts" >/dev/null
}
generate_fixture "$fixture_dir"
expect_file() {
  local file="$1" expected="$2"
  [[ -f "$file" ]] || fail "the generator did not write $file"
  [[ "$(cat "$file")" == "$expected" ]] ||
    fail "$file is not in the committed adapter form; it reads: $(cat "$file")"
  [[ "$(tail -c 1 "$file" | od -An -c | tr -d ' ')" == '\n' ]] ||
    fail "$file does not end with a newline"
}
expect_file "$fixture_commands/fixture-short.md" "---
description: Prove the short description reaches the command
---

Follow the attached canonical OpenSpec skill:

@../../../.agents/skills/openspec-fixture-short/SKILL.md"
expect_file "$fixture_prompts/opsx-fixture-short.prompt.md" "---
description: Prove the short description reaches the command
---

Follow the canonical
[OpenSpec fixture-short skill](../../.agents/skills/openspec-fixture-short/SKILL.md)."
expect_file "$fixture_commands/fixture-long.md" "---
description: Fixture member of the OpenSpec family with no short description. Not a real skill.
---

Follow the attached canonical OpenSpec skill:

@../../../.agents/skills/openspec-fixture-long/SKILL.md"
[[ "$(find "$fixture_commands" ! -type d | wc -l)" -eq 2 ]] ||
  fail "the generator wrote a command for a skill outside the OpenSpec family"
[[ "$(find "$fixture_prompts" ! -type d | wc -l)" -eq 2 ]] ||
  fail "the generator wrote a prompt for a skill outside the OpenSpec family"
# The skill adapter's subject is the skill's name read as words, and its
# frontmatter, metadata included, is carried through verbatim.
grep -Fqx "Follow the attached canonical openspec fixture short skill:" \
  "$fixture_skills/openspec-fixture-short/SKILL.md" ||
  fail "the skill adapter's subject is not the skill's name read as words"
grep -Fqx "  short-description: Prove the short description reaches the command" \
  "$fixture_skills/openspec-fixture-short/SKILL.md" ||
  fail "the skill adapter did not carry the metadata block through verbatim"
grep -Fqx "disable-model-invocation: true" "$fixture_skills/openspec-fixture-short/SKILL.md" ||
  fail "the skill adapter dropped disable-model-invocation"

# --- 13: --check passes on what the generator just wrote, and names a
# stale, a missing and an orphaned adapter, each, without writing anything.
check_fixture() {
  bash "$generator" --check --agents-dir "$fixture_dir" --claude-dir "$fixture_skills" \
    --commands-dir "$fixture_commands" --prompts-dir "$fixture_prompts" 2>&1
}
check_fixture >/dev/null || fail "--check rejects the tree the generator just wrote"
generate_fixture "$fixture_dir"
check_fixture >/dev/null || fail "a second run of the generator is not idempotent"
echo "edited" >>"$fixture_commands/fixture-short.md"
output="$(check_fixture)" && fail "--check accepted a hand-edited command"
grep -Fq "stale: $fixture_commands/fixture-short.md" <<<"$output" ||
  fail "--check did not name the stale command: $output"
grep -Fqx "edited" "$fixture_commands/fixture-short.md" ||
  fail "--check rewrote a file; it must write nothing"
generate_fixture "$fixture_dir"
rm "$fixture_prompts/opsx-fixture-long.prompt.md"
output="$(check_fixture)" && fail "--check accepted a missing prompt"
grep -Fq "missing: $fixture_prompts/opsx-fixture-long.prompt.md" <<<"$output" ||
  fail "--check did not name the missing prompt: $output"
generate_fixture "$fixture_dir"
cp "$fixture_skills/fixture-single-file/SKILL.md" "$TEST_TMPDIR/orphan.md"
mkdir "$fixture_skills/fixture-gone"
cp "$TEST_TMPDIR/orphan.md" "$fixture_skills/fixture-gone/SKILL.md"
output="$(check_fixture)" && fail "--check accepted an orphaned skill adapter"
grep -Fq "orphaned: $fixture_skills/fixture-gone/SKILL.md" <<<"$output" ||
  fail "--check did not name the orphaned skill adapter: $output"
generate_fixture "$fixture_dir"
[[ ! -d "$fixture_skills/fixture-gone" ]] || fail "the generator left an orphaned skill adapter"

# --- 14: a member that leaves the family loses its command and prompt; a
# prompt the generator does not own stays; and the generator refuses to
# remove an opsx- file that is not one of its pointers.
echo "A prompt of the repository's own." >"$fixture_prompts/release.prompt.md"
family_src="$TEST_TMPDIR/fixture-family-src"
cp -r "$fixture_dir" "$family_src"
rm -rf "$family_src/openspec-fixture-long"
generate_fixture "$family_src"
[[ ! -e "$fixture_commands/fixture-long.md" && ! -e "$fixture_prompts/opsx-fixture-long.prompt.md" ]] ||
  fail "the generator kept the command or prompt of a skill that left the family"
[[ -f "$fixture_prompts/release.prompt.md" ]] ||
  fail "the generator removed a prompt it does not own"
echo "Hand-written." >"$fixture_prompts/opsx-handwritten.prompt.md"
if generate_fixture "$family_src" 2>/dev/null; then
  fail "the generator removed, or kept silently, an opsx- prompt that is not its pointer"
fi
[[ -f "$fixture_prompts/opsx-handwritten.prompt.md" ]] ||
  fail "the generator removed a hand-written opsx- prompt"
rm "$fixture_prompts/opsx-handwritten.prompt.md"
rm -rf "$family_src/openspec-fixture-short"
generate_fixture "$family_src"
[[ ! -d "$fixture_commands" ]] ||
  fail "the generator left an empty commands directory once the family had no member"

# --- 15: the generator refuses an empty output directory before any rm, and
# a partial set of directories, which would send the rest of its output to
# the real checkout.
if bash "$generator" --agents-dir "$fixture_dir" --claude-dir "" \
  --commands-dir "$fixture_commands" --prompts-dir "$fixture_prompts" >/dev/null 2>&1; then
  fail "the generator accepted an empty --claude-dir"
fi
if bash "$generator" --agents-dir "$fixture_dir" --claude-dir "$fixture_skills" \
  --commands-dir "" --prompts-dir "$fixture_prompts" >/dev/null 2>&1; then
  fail "the generator accepted an empty --commands-dir"
fi
if bash "$generator" --agents-dir "$fixture_dir" --claude-dir "$fixture_skills" >/dev/null 2>&1; then
  fail "the generator accepted --agents-dir and --claude-dir without --commands-dir and --prompts-dir"
fi

# --- 15b: a registry's commands, from its top-level [commands.<group>]
# table, become /<workflow>:<name> and a
# <workflow>-<name> prompt, in exactly the committed form. A file without
# the workflow sentence is never touched, a command that is gone loses its
# files, --check names a stale one, an unreadable registry stops the run
# before it removes anything, and the registry and the commands root are
# given together or not at all.
# The registry is read by tools/planning, which a repository without the
# openspec module does not carry; there the generator writes no command.
if [[ -f "$root/tools/planning/workflow.py" ]]; then
  fixture_registry="$TEST_TMPDIR/workflow.toml"
  fixture_root="$TEST_TMPDIR/fixture-command-root"
  printf '%s\n' '[commands.plan]' 'go = "openspec-fixture-short"' \
    'stay = "openspec-fixture-long"' >"$fixture_registry"
  generate_workflow() {
    bash "$generator" --agents-dir "$fixture_dir" --claude-dir "$fixture_skills" \
      --commands-dir "$fixture_commands" --prompts-dir "$fixture_prompts" \
      --workflow-registry "$fixture_registry" --commands-root "$fixture_root" "$@"
  }
  generate_workflow >/dev/null || fail "the generator failed on a workflow with commands"
  # A command names no tier, so a registry whose default is another tier
  # produces the same files.
  default_root="$TEST_TMPDIR/default-command-root"
  default_registry="$TEST_TMPDIR/default-workflow.toml"
  {
    printf '%s\n' 'default = "strict"' ''
    cat "$fixture_registry"
  } >"$default_registry"
  bash "$generator" --agents-dir "$fixture_dir" --claude-dir "$TEST_TMPDIR/default-skills" \
    --commands-dir "$TEST_TMPDIR/default-commands" --prompts-dir "$TEST_TMPDIR/default-prompts" \
    --workflow-registry "$default_registry" --commands-root "$default_root" >/dev/null ||
    fail "the generator failed on a registry whose default is strict"
  cmp -s "$fixture_root/plan/go.md" "$default_root/plan/go.md" ||
    fail "a registry default changed a generated plan command"
  if grep -Fq -- '--workflow=' "$fixture_root/plan/go.md" "$fixture_prompts/plan-go.prompt.md"; then
    fail "a generated command tells the skill to pass --workflow=<value>"
  fi
  expect_file "$fixture_root/plan/go.md" "---
description: Prove the short description reaches the command
---

This is \`/plan:go\`, of the \`plan\` command group. It passes no \`--workflow\`, so it runs the repository's default tier.

Follow the attached canonical skill:

@../../../.agents/skills/openspec-fixture-short/SKILL.md"
  expect_file "$fixture_prompts/plan-go.prompt.md" "---
description: Prove the short description reaches the command
---

This is \`/plan-go\`, of the \`plan\` command group. It passes no \`--workflow\`, so it runs the repository's default tier.

Follow the canonical
[openspec-fixture-short skill](../../.agents/skills/openspec-fixture-short/SKILL.md)."
  mkdir -p "$fixture_root/mine"
  echo "A command of the repository's own." >"$fixture_root/mine/own.md"
  echo "edited" >>"$fixture_root/plan/go.md"
  output="$(generate_workflow --check 2>&1)" && fail "--check accepted a hand-edited workflow command"
  grep -Fq "stale: $fixture_root/plan/go.md" <<<"$output" ||
    fail "--check did not name the stale workflow command: $output"
  grep -Fq "mine/own.md" <<<"$output" &&
    fail "--check reported a command the generator does not own: $output"
  sed -i '/^stay = /d' "$fixture_registry"
  generate_workflow >/dev/null
  [[ ! -e "$fixture_root/plan/stay.md" && ! -e "$fixture_prompts/plan-stay.prompt.md" ]] ||
    fail "the generator kept the command or prompt of a workflow command that is gone"
  [[ -f "$fixture_root/mine/own.md" && -f "$fixture_prompts/release.prompt.md" ]] ||
    fail "the generator removed a command or prompt it does not own"
  generate_workflow --check >/dev/null || fail "--check rejects the workflow commands just written"
  mkdir -p "$fixture_root/empty"
  generate_workflow >/dev/null
  [[ -d "$fixture_root/empty" ]] || fail "the generator removed an empty folder it does not own"
  cp "$fixture_registry" "$TEST_TMPDIR/workflow.toml.good"
  echo 'garbage = [' >>"$fixture_registry"
  generate_workflow >/dev/null 2>&1 && fail "the generator accepted a registry it cannot read"
  [[ -f "$fixture_root/plan/go.md" && -f "$fixture_prompts/plan-go.prompt.md" ]] ||
    fail "an unreadable registry cost the workflow commands already written"
  cp "$TEST_TMPDIR/workflow.toml.good" "$fixture_registry"
  if bash "$generator" --agents-dir "$fixture_dir" --claude-dir "$fixture_skills" \
    --commands-dir "$fixture_commands" --prompts-dir "$fixture_prompts" \
    --workflow-registry "$fixture_registry" >/dev/null 2>&1; then
    fail "the generator accepted --workflow-registry without --commands-root"
  fi
fi

# --- 16: a skill's text is ours to redistribute. No file under
# .agents/skills/ carries text under a noncommercial license, which every
# repository made from this one would inherit; a skill adapted from an
# upstream source says so in its references/NOTICE.md and carries that
# source's license text; and every research skill has a notice, since that
# family is the one adapted from outside sources.
if grep -rliE 'non-?commercial|BY-NC' "$agents_skills" >/dev/null; then
  fail "a file under .agents/skills names a noncommercial license: $(grep -rliE 'non-?commercial|BY-NC' "$agents_skills" | head -1)"
fi
for notice in "$agents_skills"/*/references/NOTICE.md; do
  [[ -f "$notice" ]] || continue
  skill="${notice#"$agents_skills"/}"
  skill="${skill%%/*}"
  if grep -q '| MIT |' "$notice" && ! grep -q 'Permission is hereby granted, free of charge' "$notice"; then
    fail "$skill's NOTICE.md names an MIT source but does not carry the MIT license text"
  fi
  if grep -q '| Apache-2.0 |' "$notice" && [[ ! -f "$(dirname "$notice")/LICENSE-Apache-2.0.txt" ]]; then
    fail "$skill's NOTICE.md names an Apache-2.0 source but references/LICENSE-Apache-2.0.txt is missing"
  fi
done
for skill_dir in "$agents_skills"/*/; do
  if [[ "$(metadata_field module "$skill_dir/SKILL.md")" == research ]]; then
    [[ -f "$skill_dir/references/NOTICE.md" ]] ||
      fail "$(basename "$skill_dir") is a research skill without references/NOTICE.md saying where its text comes from"
  fi
done

# --- 17: a request for a proposal reaches write-proposal, which every
# repository has and which writes from a template carrying every section a
# reviewer reads. It is model-invocable, unlike the planning step after it.
proposal_skill="$agents_skills/write-proposal"
if [[ ! -f "$proposal_skill/SKILL.md" ]]; then
  fail "write-proposal is missing: a request for a proposal has no skill that writes one"
else
  [[ "$(metadata_field module "$proposal_skill/SKILL.md")" == agents ]] ||
    fail "write-proposal must belong to the agents module, so a repository without OpenSpec has it"
  ! grep -Fq 'disable-model-invocation' "$proposal_skill/SKILL.md" ||
    fail "write-proposal must stay model-invocable: a plain request for a proposal reaches it"
  for section in Summary Problem 'What the repository has today' 'Options considered' \
    Recommendation 'Scope and non-goals' Risks 'Open questions' 'Next step'; do
    grep -Fqx "## $section" "$proposal_skill/references/template.md" 2>/dev/null ||
      fail "write-proposal's references/template.md has no '## $section' section"
  done
fi

# --- 18: the core reviewers and auditors read the repository's overlay,
# .agents/project.toml, which the core agents module owns. code-review adds the
# overlay's review priorities after its own order and reports a hand edit under
# its generated paths as a boundary violation; it reads the overlay itself when
# no main conversation hands it the lists. None of the three core skills names
# an openspec skill outside an openspec fence, since they run without that
# module.
flatten() { tr '\n' ' ' | tr -s ' '; }
check_skill_phrase() {
  local name="$1" phrase="$2"
  grep -Fq -- "$phrase" <<<"$(flatten <"$agents_skills/$name/SKILL.md")" ||
    fail "$name/SKILL.md does not name: $phrase"
}
check_skill_phrase_absent() {
  local name="$1" phrase="$2"
  if grep -Fq -- "$phrase" <<<"$(flatten <"$agents_skills/$name/SKILL.md")"; then
    fail "$name/SKILL.md names $phrase, which it must not"
  fi
}
core_skill_outside_openspec_fence() {
  awk '/<!-- module:begin openspec -->/ { skip = 1; next }
       /<!-- module:end openspec -->/ { skip = 0; next }
       !skip' "$agents_skills/$1/SKILL.md"
}
# shellcheck disable=SC2016 # backticks are literal Markdown code spans in the phrases
{
  check_skill_phrase code-review '`.agents/project.toml`'
  check_skill_phrase code-review 'the overlay'"'"'s `[review].priorities` in `.agents/project.toml`, after items 1 to 6, in the order the file lists them'
  check_skill_phrase code-review 'a hand edit under `[paths].generated` in `.agents/project.toml` is a boundary violation'
  check_skill_phrase code-review 'uv run python -m tools.agents.project_overlay match'
  check_skill_phrase code-review 'when no main conversation hands over the lists, read `[review].priorities` and `[paths].generated` from `.agents/project.toml` yourself'
}
# shellcheck disable=SC2016 # backticks are literal Markdown code spans in the phrases
{
  check_skill_phrase_absent security-audit 'Fill this in'
  check_skill_phrase security-audit 'The surfaces come from `.agents/project.toml`'"'"'s `[[surfaces]]`, most valuable first, each with its `why` and `paths`'
  check_skill_phrase security-audit 'Where the overlay names none, derive them from the tree and `AGENTS.md`, using the typical entries below as the list, and say in the report that you did'
  check_skill_phrase security-audit '**Untrusted input parsing**'
  check_skill_phrase code-auditor '`.agents/project.toml`'
  check_skill_phrase code-auditor 'each path in `[paths].recorded` is a fence, a contract compared as it stands'
  check_skill_phrase code-auditor 'each path in `[paths].generated` is a fence too, derived and never hand-edited'
  check_skill_phrase code-auditor 'Fill this in for the project; until it is, derive it from the tree and say in the report that you did'
}
# The check holds only where its fences can be seen: in the template, which
# has no answers file and keeps every marker, where the openspec skills are
# absent, so nothing may name one, or where the core skills still carry their
# openspec markers. The template is named on its own, so deleting a marker
# there cannot switch the check off. A generated repository that keeps the openspec module
# has init drop the marker lines and keep the fenced bullet, which then reads as
# unfenced text this check cannot tell from prose, so it does not apply there.
# The decision is made once for the repository, not per file: a core skill
# with no fence of its own (code-review) is still held wherever the fences are
# visible. openspec-propose stands for the module's skills: init removes the
# whole family together, so one member's presence says the module is kept.
fences_visible=0
[[ -f "$root/.agents/selection.toml" ]] || fences_visible=1
[[ -d "$agents_skills/openspec-propose" ]] || fences_visible=1
for core in code-review security-audit code-auditor; do
  if grep -Fq '<!-- module:begin openspec -->' "$agents_skills/$core/SKILL.md"; then
    fences_visible=1
  fi
done
if [[ "$fences_visible" -eq 1 ]]; then
  for core in code-review security-audit code-auditor; do
    if grep -Eq 'openspec-|opsx:' <<<"$(core_skill_outside_openspec_fence "$core")"; then
      fail "$core/SKILL.md names an openspec skill outside its openspec fence; the core reviewers run without that module"
    fi
  done
fi

echo 'Skill contract passed.'
