#!/usr/bin/env bash
# The project's OpenSpec schemas: openspec/config.yaml defaults to lean, the
# three project schemas (lean, poc, strict) validate with the pinned CLI, and a
# new change lists the artifacts its schema promises -- lean without design or
# workpackages, poc without specs, strict with workpackages between design and
# tasks. Runs on a scratch copy of openspec/, so the CLI never writes into the
# checkout.
set -euo pipefail
script_source="$(readlink -f -- "${BASH_SOURCE[0]}")"
root="$(cd -- "$(dirname -- "$script_source")/../../.." && pwd)"
# The CLI pinned by tools/openspec/package.json and its lockfile, installed
# by `make setup-openspec`.
openspec="$root/tools/openspec/node_modules/.bin/openspec"

fail() {
  echo "FAIL: $1" >&2
  exit 1
}

# Without the pinned CLI the schemas cannot be exercised. That is a skip,
# said plainly, rather than a failure, so a checkout that never installed the
# CLI still runs the rest of the suite -- except where LINEEXTRACTION_REQUIRE_OPENSPEC
# is set, as CI sets it, so that the gate can never pass on a skip.
if [[ ! -x "$openspec" ]]; then
  if [[ -n "${LINEEXTRACTION_REQUIRE_OPENSPEC:-}" ]]; then
    fail "the pinned OpenSpec CLI is not installed at tools/openspec/node_modules -- run make setup-openspec"
  fi
  echo "SKIPPED: the OpenSpec schema contract did not run -- the pinned CLI is not installed at tools/openspec/node_modules; run make setup-openspec"
  exit 0
fi

scratch="$(mktemp -d)"
trap 'rm -rf "$scratch"' EXIT
export HOME="$scratch/home" XDG_CONFIG_HOME="$scratch/xdg-config" XDG_DATA_HOME="$scratch/xdg-data"
mkdir -p "$HOME" "$XDG_CONFIG_HOME" "$XDG_DATA_HOME"
export OPENSPEC_TELEMETRY=0 OPENSPEC_NO_UPDATE_CHECK=1

grep -Eq '^schema: lean$' "$root/openspec/config.yaml" ||
  fail "openspec/config.yaml does not declare schema: lean"

copy="$scratch/project"
mkdir -p "$copy/openspec"
cp -r "$root/openspec/." "$copy/openspec/"
for schema in lean poc strict; do
  (cd "$copy" && "$openspec" schema validate "$schema") >/dev/null ||
    fail "openspec schema validate $schema fails"
done

for schema in lean poc strict; do
  grep -Eq '^  tracks: tasks\.md$' "$root/openspec/schemas/$schema/schema.yaml" ||
    fail "the $schema schema's apply phase does not track tasks.md"
done
for schema in lean poc; do
  grep -Fq "\`Validate:\` (a backticked command, or" "$root/openspec/schemas/$schema/schema.yaml" ||
    fail "the $schema schema's tasks instruction does not allow Validate: none -- <reason>"
done
if grep -Fq "make check\` passes after the last task" "$root/openspec/schemas/strict/templates/workpackage.md"; then
  fail "the work-package template asks for make check at every work package"
fi
if grep -Fq 'boundary validation' "$root/openspec/schemas/strict/templates/workpackage.md"; then
  fail "the work-package template names a boundary validation the repository does not define"
fi

(cd "$copy" && "$openspec" new change lean-probe >/dev/null) ||
  fail "openspec new change failed"
for schema in poc strict; do
  (cd "$copy" && "$openspec" new change "$schema-probe" --schema "$schema" >/dev/null) ||
    fail "openspec new change --schema $schema failed"
done
for probe in lean-probe poc-probe strict-probe; do
  (cd "$copy" && "$openspec" status --change "$probe" --json) >"$scratch/$probe.json" ||
    fail "openspec status failed on $probe"
done

# A poc change has no spec deltas; skip_specs: true is what lets it validate.
poc="$copy/openspec/changes/poc-probe"
grep -Eq '^skip_specs: true$' "$poc/.openspec.yaml" ||
  fail "openspec new change --schema poc did not mark the change skip_specs: true"
cat >"$poc/proposal.md" <<'MD'
## Why

The probe proves a proof of concept validates without spec deltas.

## What Changes

- Nothing outside this probe.

## Question

Does a poc change validate with no spec deltas?

## Impact

None.

## Decisions

- None.
MD
cp "$root/tools/planning/tests/fixtures/poc-good/tasks.md" "$poc/tasks.md"
(cd "$copy" && "$openspec" validate poc-probe --strict >/dev/null) ||
  fail "a poc change with no spec deltas does not validate"

# The proposal instructions carry the documentation duty to every harness.
for artifact in proposal workpackages tasks; do
  (cd "$copy" && "$openspec" instructions "$artifact" --change "strict-probe" --json) >"$scratch/$artifact.json" ||
    fail "openspec instructions $artifact failed"
done
python3 - "$scratch" <<'PY2' || fail "the instructions do not carry the documentation duty"
import json
import sys
from pathlib import Path

scratch = Path(sys.argv[1])


def rules(artifact: str) -> str:
    data = json.loads((scratch / f"{artifact}.json").read_text())
    return " ".join(" ".join(data.get("rules") or []).split())


problems = []
proposal = rules("proposal")
for phrase in (
    "tools/agents/doc_impact.py",
    "Impact list as made stale",
    "--term=--flag",
    "found by its --path, not as a term",
    "Lister terms: line",
):
    if phrase not in proposal:
        problems.append(f"the proposal rules do not name: {phrase}")
workpackages = rules("workpackages")
for phrase in (
    "names as made stale",
    "never collected into a final documentation work package",
):
    if phrase not in workpackages:
        problems.append(f"the workpackages rules do not name: {phrase}")
# The decision log reaches every schema, so its rule rides the tasks
# artifact: lean and poc, the two schemas that run unattended, have no
# workpackages artifact at all.
tasks = rules("tasks")
for phrase in (
    "decisions.md",
    "reviewed by openspec-walkthrough",
):
    if phrase not in tasks:
        problems.append(f"the tasks rules do not name: {phrase}")
for problem in problems:
    print(f"  {problem}", file=sys.stderr)
sys.exit(1 if problems else 0)
PY2

python3 - "$scratch" <<'PY' || fail "a new change does not list its schema's artifacts"
import json
import sys
from pathlib import Path

scratch = Path(sys.argv[1])
cases = {
    "lean-probe": ("lean", {"specs": ["proposal"], "tasks": ["specs"]}, ["design", "workpackages"]),
    "poc-probe": ("poc", {"tasks": ["proposal"]}, ["specs", "design", "workpackages"]),
    "strict-probe": (
        "strict",
        {"workpackages": ["design", "specs"], "tasks": ["workpackages"]},
        [],
    ),
}
problems = []
for probe, (schema, requires, absent) in cases.items():
    status = json.loads((scratch / f"{probe}.json").read_text())
    artifacts = {a["id"]: a for a in status["artifacts"]}
    if status.get("schemaName") != schema:
        problems.append(f"{probe}: schema is {status.get('schemaName')!r}, not {schema!r}")
    for name in absent:
        if name in artifacts:
            problems.append(f"{schema}: has a {name} artifact")
    for name, needs in requires.items():
        found = artifacts.get(name)
        if found is None:
            problems.append(f"{schema}: no {name} artifact")
        elif sorted(found.get("requires", [])) != needs:
            problems.append(f"{schema}: {name} requires {found.get('requires')}, not {needs}")
for problem in problems:
    print(f"  {problem}", file=sys.stderr)
sys.exit(1 if problems else 0)
PY

echo "OpenSpec schema contract passed."
