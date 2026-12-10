# The shared task format

A task has one format in this repository. It lives in an OpenSpec change's
`tasks.md` (`openspec/changes/<name>/tasks.md`) or, in a change on the
project's `strict` schema, is split between that change's work packages and its
`tasks.md` index. This is the definition all of them point at;
`make task-format-check` enforces it over every open change on the branch, and
`tools/planning/tests/test_task_format.py` exercises each rule below that a
checker can see.

Which form a change uses is decided by the schema its own `.openspec.yaml`
names: `lean` and `poc` group full-format tasks
[into work packages inside `tasks.md`](#on-the-lean-and-poc-schemas-work-packages-in-tasksmd);
`strict` uses
[work packages and an index](#on-the-strict-schema-work-packages-and-the-index);
`spec-driven`, and a change that names no schema, keeps the full format below in
`tasks.md`. The check reports a schema it does not know. The three project
schemas live in `openspec/schemas/`, `lean` is the default in
`openspec/config.yaml`.

A task is the unit an apply run implements and, under `per-task`, commits and
reviews: small enough that one review and one commit cover it, test-first, naming exactly what it touches and
how to check it.

## Groups

Tasks are organized into numbered groups, at OpenSpec's own template heading
level: `## N. Group title`. `N` is a positive integer, unique within the file.

## A task

```markdown
- [ ] N.M <imperative title stating the observable outcome>
  - Test: `<path>::<test name>` -- fails today because <reason>
  - Change: `<path>`, `<path>`
  - Validate: `<command>`
```

- `N` matches the enclosing group's number. `M` counts from 1 within the group
  and increases by exactly one for each task in it; task numbers are unique
  within the file.
- The checkbox is `- [ ]` until the task is done, then `- [x]`.
- The title states what will be observably different once the task lands, not
  the mechanism ("Reject a blank name with an error that says so", not "Fix
  the greet bug").
- Exactly three required sub-bullets, in this order:
  - **`Test:`** names the test the task's change makes pass — a test id such
    as the pytest node id
    `python/lineextraction/tests/test_greet.py::test_rejects_a_blank_name`, or
    another stack's test file and case — and says why it fails today. Two other forms: a
    task that changes no behavior (documentation, a comment, a rename an
    existing test already covers) writes `none -- <reason>`; and a task whose
    test an earlier task has already satisfied says `will pass on arrival`, with
    why, and names the perturbation that will show the test is not vacuous. The
    loop's own rules say what a green-on-arrival task must then record
    (`.agents/skills/change-workflow/references/task-loop.md`, step 1).
  - **`Change:`** lists, in backticks, the paths the task is expected to touch.
  - **`Validate:`** holds at least one command, in backticks, that proves the
    task, or `none -- <reason>` where no check covers it, such as prose that
    changes no link. Run the whole test file that `Test:`'s id names, with
    its stack's runner (`uv run pytest <file>` for a Python test), and its
    direct consumers; `make check` in a task
    needs a reason in the change, since CI's `gate` job runs it on every push of
    a ready pull request.
    Do not narrow it. A `-k` expression has to match the test's own name, and
    silently selects something else — or nothing — when it does not; a single
    node id runs that test alone, so a regression the task caused elsewhere in
    the same file goes unseen. Both failure modes are real and easy to miss: a
    command that ran the previous task's test and reported success, and
    a command that could not see the one test exercising the branch its task was
    most likely to break. Those two passes are the reason, not the runtime —
    whatever a file costs, a command that cannot fail proves nothing.

    Where no test id names a file, the command is whatever does prove the
    task: the runner of the stack a `Test:` case belongs to, or the check that
    covers the files a `Test: none` task changes.
- A fourth sub-bullet, **`Outcome:`**, immediately after `Validate:`, is added
  once the task has been attempted: what actually happened, if it differs from
  the plan, or why an item stayed open. Optional in general, and required for a
  task whose test passed on arrival, where it carries the two things that stand
  in for the red step — see below.

  A `Validate:` command the session cannot run -- one
  `tools/dev/check-available.sh` reports unavailable, exit 77, because its
  program is not installed or a target needs a Docker daemon that does not
  answer -- is recorded on a line
  beginning `Deferred:`, one per command, indented under the `Outcome:`
  sub-bullet (four spaces), in the form
  `Deferred: <command> -- <reason the check gave>`. The line stays until a run
  that can run the command records the command, its result and the date in its
  place.
- A sub-bullet never carries a checkbox: OpenSpec counts every checkbox in a
  `tasks.md` as a task, so a checkbox one level down would be misread as one.

## On the `lean` and `poc` schemas: work packages in `tasks.md`

A change on `lean` or `poc` has no work-package files: `tasks.md` holds
everything. Each group is a work package, and its tasks are in the full format
above:

```markdown
## 2. WP-002 Report the result

Depends: WP-001
Covers: Each record is reported; Empty input is rejected

- [ ] 2.1 Print one line per parsed record
  - Test: `tools/x/tests/test_report.py::test_one_line` -- fails today because nothing prints
  - Change: `tools/x/report.py`
  - Validate: `uv run pytest tools/x/tests/test_report.py`
```

- The heading is `## N. WP-NNN <title>`, `NNN` being `N` zero-padded to three
  digits.
- The first line under it, blank lines aside, is `Depends:`: what this work
  package needs from earlier ones, separated by commas, or `none`. An entry is
  a whole work package, `WP-NNN`, or one task of it, `N.M`, which means that
  work package's tasks up to and including `N.M` and nothing after. A work
  package that is not earlier in the file is reported, and so is a task its
  work package does not hold. Naming only the task a work package needs lets
  it run while the rest of that work package is still going, or parked in a
  later task;
  `tools.planning.waves deps` lists each entry with the paths the
  two footprints share, so a dependency that may be false can be questioned.
  In a wave, a task ticked on another work package's sub-branch reaches the
  change branch only when that sub-branch merges, so a task dependency lets
  a work package join a wave only once the task it names was ticked before
  the wave began.
- On `lean`, the next line is `Covers:`: each requirement the work package
  implements, by its `### Requirement:` heading in the change's spec deltas,
  separated by `; `. A `poc` change has no spec deltas and no `Covers:` line,
  and its `.openspec.yaml` sets `skip_specs: true`; the check reports one that
  does not. A `lean` change that sets `skip_specs: true` has no requirement to
  cover either, and its groups need no `Covers:` line.
- Whether a `Covers:` name matches a delta requirement is checked by
  `openspec-verify`, not by the format check.
- An optional `Touches:` line follows, after `Covers:` on `lean` and after
  `Depends:` on `poc`; on a `lean` change that sets `skip_specs: true` it
  follows `Depends:`, or follows a `Covers:` line where the group keeps one.
  It holds the paths the work package's tasks touch, each a
  repository-relative path or glob in backticks, separated by commas, an
  entry ending `/` naming a directory's whole subtree. The check holds it to
  the tasks: it reports a malformed entry and every `Change:` path no entry
  covers, a path inside the change's own folder aside.
  It is what lets a run execute several work packages at once -- two may
  share a wave only where their footprints do not overlap. A work package
  without the line is valid and runs in a wave of its own.

## On the `strict` schema: work packages and the index

A change on the `strict` schema keeps each task in two places, held to each
other by the check: its detail in a work package, and its checkbox in
`tasks.md`. Work packages are written before `tasks.md`, so the check reads them
whether or not the index exists yet.

### A work package

One per task group: `workpackages/WP-NNN-<slug>.md`, `NNN` being the group's
number zero-padded to three digits, headed `# WP-NNN: <title>`. Its
second-level sections, all present and in this order:

1. **Goal** — what is true once it is done.
2. **Scope** — what it changes.
3. **Out of scope** — what it leaves to another work package or change.
4. **Prerequisites** — other work packages, by number, or `none`.
5. **Requirements covered** — each requirement it implements, by its
   `### Requirement:` heading in the change's spec deltas, never restated.
6. **Constraints** — the design constraints that bind it.
7. **Test-first specification** — the tests written first, and what each
   proves.
8. **Tasks** — one block per task.
9. **Acceptance criteria** — checkboxes.
10. **Definition of done** — checkboxes.

A task block in `## Tasks`:

```markdown
### N.M <imperative title stating the observable outcome>

- Test: `<path>::<test name>` -- fails today because <reason>
- Change: `<path>`, `<path>`
- Validate: `<command>`
```

- Every heading in the section is a block heading, `### N.M <title>`; `N` is
  the work package's own number, and `M` counts from 1 without gaps.
- `Test:`, `Change:`, `Validate:` and the optional `Outcome:` are top-level
  bullets, with the same values and order as the full format's sub-bullets.
- No checkbox anywhere in the section: a task is ticked in `tasks.md` only. The
  Acceptance criteria and Definition of done keep their own checkboxes, which
  OpenSpec does not count as tasks; the task loop ticks them, or gives them an
  `Outcome:` note, once the work package's last task is done.

### The index

`tasks.md` holds the change's only task checkboxes, and nothing else in a
group:

```markdown
## N. WP-NNN <the work package's title>

- [ ] N.M <the block's title>
```

- One group per work package, once each, `NNN` being `N` zero-padded and naming
  exactly one work-package file; the group's title is the work package's.
- One line per block of that work package, in its order and under the block's
  title; no sub-bullet, no prose.
- Every task in the index has its block, every block has its index line, and
  every work package has its group.

## Rules a checker could not see anyway

- One task is one commit scope under `per-task`, and a work package is one
  under `per-wp`, `batch` and `none`. A scope is staged, reviewed and fixed
  where its cadence reviews it, then committed once, with its fixes and
  records; the loop never amends or rebases. Under `none` nothing is
  reviewed, and under `batch` each work package is committed at its
  boundary, the branch is the review scope, and the fix pass after the last
  work package is one commit.
- A change to a parser or writer for a recorded format is preceded by, or
  accompanied by, a golden task that proves it against recorded input.
- A golden re-baseline is a task of its own, with its diff explained. A
  recorded contract is what other code and other people rely on, so a
  re-baseline is a decision, never a side effect.
- A task that changes a computed result names the expected value it
  reproduces. Never loosen a tolerance or round an expected value to make a task
  pass.
- The task's red step — running the test named in `Test:` before making the
  change — must fail for the reason the task gives. Failing for a different
  reason is a stop, because the task list's model of the code is wrong.
- A test that passes on arrival is not by itself a stop, since a later task
  pinning what an earlier one built is the normal case. It must be satisfied
  for the reason the task gave, and the `Outcome:` must record that reason
  together with a perturbation of the behavior the task names and the failure
  it produced. The perturbation is restored before the task's own change
  begins. The loop states this in full
  (`.agents/skills/change-workflow/references/task-loop.md`, step 1); it
  is repeated here only because this file states the shape of what `Outcome:`
  then holds.
- `Validate:` runs after the task's own change, and again only when a later
  edit, a review fix included, touches a path that check covers; a
  `none -- <reason>` task has nothing to rerun.

## Where the format is enforced

- `tools/planning/tests/test_task_format.py` — each rule above that a checker
  can see, mostly by perturbing the well-formed changes under
  `tools/planning/tests/fixtures/`.
- `make task-format-check`, part of `make test` and so of `make check` —
  every change folder under `openspec/changes/` (never
  `openspec/changes/archive/`) on the branch, each by its own schema.
  `uv run python -m tools.planning.task_format <folder or tasks.md>` runs the
  same check on one change.
- The `lean`, `poc` and `strict` schemas under `openspec/schemas/` state their
  forms in their `tasks` (and, on `strict`, `workpackages`) instructions and
  templates, and `openspec/config.yaml`'s `rules.tasks` and
  `rules.workpackages` point both steps at this document, so `/opsx:propose`
  and `openspec-propose` write it. `openspec-propose`, `openspec-update` and
  `openspec-apply` run the check themselves.

## The lines beside the schema, and the decision log

This section lists the lines a change's `.openspec.yaml` carries beside its
schema, and the statuses a decision-log entry takes.

A change's `.openspec.yaml` may carry nine lines besides its `schema:`,
and `workflow write` writes the tier's `workflow:` and `profile:` in one
go, plus `grants:` and `decisions:` where the tier or the flag sets them
(see [Agent tooling](agent-tooling.md#workflows)).
`make task-format-check` reads every one of them but the profile:

- `loop:` is the review cadence of the task loop: `per-task` (each task's
  staged changes), `per-wp` (a work package's staged changes), `batch` (the
  branch from its merge base) or `none`.
- `autonomy:` is how far a run goes before it stops for a person:
  `supervised`, `task`, `workpackage`, `unattended` or
  `full-unattended`. The fifth carries the change past its verified
  branch -- archive, pull request or stack submission, CI to green. Online
  it runs from any source; locally only from the flag
  `--autonomy=full-unattended` that the run's start passes. From this
  line, a workflow or a session value it resolves to `unattended` for a
  local run, the source saying so. No schema defaults to it.
- `profile:` is the model profile the change's steps run on, one of the
  profiles `.agents/models.toml` defines. The check does not read it: the
  accepted names live in that registry, so an unknown one is reported by
  `tools/agents/step_models.py` where it is used, naming the change as
  its source. It ranks below a `--profile` flag and above a person's own
  `.agents/models.local.toml`; see
  [Agent tooling](agent-tooling.md#step-models).
- `parallel:`
  is the most work packages a run executes at the same time, a positive
  integer.
  The check reports anything else at the line that names it.
- `testing:` is how a task is tested: `tdd`, the red step first, or
  `test-after`, the change first and then the test its `Test:` names,
  which must pass. A task's format is the same under both: `Test:` stays
  required.
- `refine:` is whether a run needs the refine step's verdict first:
  `required`, `recommended` or `off` (see
  [The refine record](#the-refine-record)).
- `grants:` is a flow list of the classes of hard stop the change accepts
  in advance -- `toolchain`, `recorded-contract`, `scope`, `architecture`,
  `compatibility` -- such as `grants: [toolchain, recorded-contract]`. A
  run handles a granted class as a `decide` finding at its level instead
  of stopping. A credential, a never-commit path, a gate and a
  prerequisite are never grantable, and the check says so where a line
  names one. A change with no such line takes its workflow's grants, and a
  tier may write the line; no flag or session value adds any.
- `workflow:` is the workflow, from `.agents/workflow.toml`, whose values
  the change takes where it names none of its own -- `workflow: standard`.
  It must name a workflow on the change's schema; the check reports an
  unknown name or another schema's workflow at the line. The old names
  `plan` and `poc` are accepted as aliases of `standard` and `fast`, and
  `spec` is reported, naming the `loop: per-task` line a `lean` change
  takes instead.
- `decisions:` is the status a run records a decision it took on its own
  with: `open`, owed a person's review before the archive, or `defaulted`,
  the run's own recommendation, open to review but not owed one; a
  decision under a granted stop and a `run.scope-overflow` narrowing stay
  `open` whatever it says. It is the change's own line alone -- no flag,
  session value or workflow resolves it, though `workflow write` may write
  it -- and a change without one records `open`.

Where a change names none of them, the cadence, the level, the testing
mode, the refine setting,
the parallel limit and
the grants come from the workflow that applies: the one a run's `--workflow` flag names, else the
change's `workflow:` line, else the repository's default in
`.agents/workflow.toml` when that workflow's `schema` is the change's;
[Agent tooling](agent-tooling.md#workflows) lists the workflows.
Otherwise each defaults to its schema's value --
`lean` per work package, unattended, `tdd` and `recommended`; `poc` none,
unattended, `test-after` and `off`; `strict` and `spec-driven` per task,
supervised, `tdd` and `required`.
The limit defaults to 3 locally or 2 online.
The grants have no schema default: a change with no line, under
no workflow that sets `grants`, grants nothing. The decisions setting
comes from the change's line alone, else `open`.
`uv run python -m tools.planning.change_settings resolve <folder>` prints
what a change resolves to with the source of each: a flag, a value the
person stated in the session, the change's own line, `workflow <name>`, or
the schema. The grants are the exception: no flag or session value, and
the sources are `change`, `workflow <name>` or `none`.
`make workflow-check` holds the registry to its shape. A value outside
either set is reported at the line that names it, like an unknown schema.
The same command prints a third line for the profile -- its raw value and
`change`, or `-` and `none` where the change names none -- which it reports
rather than resolves, and a fourth for the parallel limit and its source.
The limit's source is a flag, the session, the change, the workflow, one of
the defaults (3 locally, 2 online), or the reason it was forced to 1: a schema
under characterization, or the `supervised` or `task` level -- the `per-task`
cadence reviews inside a wave instead.
Then come the testing
mode and the refine setting, each with its source. The grants come next:
the classes joined by commas, `-` for an empty list or none, then the
source, `change`, `workflow <name>` or `none`. Then the decisions setting:
its value and `change`, or `open` and `default` where the change names
none. Last comes the workflow
that applies, with `flag`, `change` or `default`, or `-` and `none` where
none does.

### The refine record

`openspec-refine` records its passes in the change's `refine.md`, each
ending with a verdict line: `Verdict: ready: unattended`,
`Verdict: ready: workpackage`, or `Verdict: not ready -- <reasons>`. The
latest line is the change's verdict, and `make task-format-check` reports
a malformed one.
`uv run python -m tools.planning.refine gate <folder>` decides whether
`openspec-apply` starts: `go` under `refine: off`, at `supervised` and
`task`, and where the verdict allows the run's level (`ready: unattended`
every level, `ready: workpackage` up to `workpackage`); otherwise `stop`
under `required` and `warn` under `recommended`.

A change folder may also hold a `decisions.md`, where a run at
`unattended` records each judgment it made for itself and each work
package it parked. Each entry is a heading
`## D-NNN -- <date> -- <scope> -- <status>` with a `What:` and a `Why:`
line. The scope is a work package `WP-NNN`, a task `N.M`, `proposal` for a
question asked while the change was written, or `verify` for a finding the
verify cap recorded. A decision's status is `open`, `accepted`, `changed` or
`defaulted`, the recommendation a run took under a change whose `decisions:`
setting is `defaulted`; a parking's is `parked` or `reopened`. A parking
also needs a `Stash:` line naming the stash it can be restored from and,
where the stash holds finished tasks' work, an `Unticked: <N.M>, <N.M>` line
naming the tasks unticked until the restore;
`uv run python -m tools.planning.decisions check <folder>` holds it to that
format and `open` lists the entries that block archiving, those still
`open` or `parked`; a `defaulted` entry never blocks, since it is open to
review but not owed one. `make task-format-check` reports a malformed log
the way it reports a malformed `tasks.md`.
