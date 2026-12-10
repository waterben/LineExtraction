# The task loop

The per-task cycle a loop entry skill (`openspec-apply`) runs once started:
red, green, tick, stage, review, fix, commit, next task. Written once here so an
entry point reuses it rather than carrying its own copy. It never runs on its
own -- an entry skill resolves a change folder and an ordered task list first,
then hands them to what follows.

The tasks are in the shared task format (`docs/development/task-format.md`).

An OpenSpec change on the `strict` schema keeps each task in two places: its
checkbox line in `tasks.md`, the change's index, and its detail in the
`### N.M <title>` block of the same number in its work package,
`workpackages/WP-NNN-*.md`. Wherever this loop names a task's `Test:`,
`Change:` or `Validate:`, such a task reads them from its work-package block;
its checkbox is in `tasks.md` alone, and `Outcome:` goes in the block.

A change on the `lean` or `poc` schema keeps each task in one place, as
`spec-driven` does: its checkbox line in `tasks.md` with its own `Test:`,
`Change:` and `Validate:` sub-bullets. Its group, `## N. WP-NNN <title>`, is
the work package, and the group's `Depends:` and `Covers:` lines say what it
needs and which spec requirements it implements.

## The review cadence

Before the first task the entry skill resolves the run's cadence and hands
it to this loop:

```bash
uv run python -m tools.planning.change_settings resolve <folder>
```

from the repository root. The entry skill appends `--loop=<value>` for its
own flag and `--session-loop=<value>` for a cadence the person stated
earlier in the session, and the same for `--autonomy`,
`--parallel`,
`--testing` and `--refine`, and `--workflow=<name>` for a workflow its
invocation names. The resolver prints one line each for the cadence, the
autonomy level, the change's model profile, the parallel limit, the
testing mode, the refine setting, the change's grants, its decisions
setting and the workflow that applies, each with where it came from. It resolves the cadence, the level, the limit and the mode;
the profile it reports for the step-model resolver, which owns that
setting's own precedence, and the refine setting is the entry skill's
gate (`tools/planning/refine.py gate`), run before this loop starts. The
decisions setting is the status a run records its own decisions with, as
[Deciding under unattended](#deciding-under-unattended) says.

The cadence decides how often the review steps (5 to 7 of
[Per task](#per-task)) run and which diff they review. The implement steps
-- red, green, tick, stage -- are the same under every cadence. A scope is
committed after its review where its cadence has one, with its fix pass: the task under `per-task`, the work package under
`per-wp`; under `batch` and `none` each work package is committed at its
boundary, and `batch`'s fix pass makes one further commit. The
reviewed diff is the scope's staged changes on top of the scope's base
commit, `git diff --cached <base sha>`, with `<base sha>` the commit `HEAD`
was when the scope began, whatever a stop committed inside it since: that
diff reads the scope's committed part and its staged part together, so a
task a stop committed is still reviewed with its scope.

- `per-task`: each task's staged changes, before its commit and before the
  next task starts -- in a wave, in its work package's worktree before that
  work package's next task, as [Waves](#waves) says.
- `per-wp`: the work package's staged changes, its tasks staged one after
  another and none committed, once the group's last task is staged and
  before its boundary validation. The work package is then committed once.
- `batch`: no review per work package, and each work package is committed
  at its boundary. The branch's whole diff from its merge base
  (`git merge-base <base branch> HEAD`) is reviewed once the last work
  package is committed; its fix pass is staged and read by a second review,
  as step 7 says.
- `none`: no review, and the implement steps are unchanged; each work
  package is committed at its boundary.
  `openspec-verify` still runs before `openspec-archive`, which refuses
  without verify's section.

Absent a flag, a stated preference, a `loop:` line or a workflow that
applies, the resolver defaults to `per-task` for a `strict` or
`spec-driven` change, `per-wp` for a `lean` change and `none` for a
`poc` change.
The stop report names the cadence and where it came from.

## The autonomy level

The same resolver call hands the loop the run's level beside the cadence.
The level decides how much one run covers and where it stops for the
person; the review steps and the implement steps are the same under every
level.

- `supervised`: stops the most. It stops after every task and at every
  work package's boundary, as `task` and `workpackage` do, and on every
  `decide` finding, every unexpected test result and every hard stop.
- `task`: covers one task, and stops after it with a stop report. Stops
  earlier on a `decide` finding, an unexpected test result or a hard
  stop.
- `workpackage`: covers one work package and stops at its boundary with a
  stop report. Stops earlier on the same three.
- `unattended`: covers the whole change. It decides for itself a question
  the tasks do not settle (see
  [Deciding under unattended](#deciding-under-unattended)), parks a work
  package a blocker confined to it stopped (see
  [Parking under unattended](#parking-under-unattended)), and stops only
  on a hard stop or when no work package it can run is left.
- `full-unattended`: everything said of `unattended` below holds for it
  too, and the run then carries the change past the end `unattended`
  stops at -- the archive, the pull request or the stack's submission,
  and that pull request's CI. That part is not the loop's:
  [A full-unattended run after verify](full-unattended.md) is where it
  is written. Online it holds from any source. In a local session only the
  flag `--autonomy=full-unattended` the run's start passes keeps the level;
  from a change's `autonomy:` line, a tier or a level
  stated earlier in the session the resolver turns it into `unattended`,
  the source followed by ` -- named in the run's start for a local run`.

Absent a flag, a stated preference or an `autonomy:` line, the resolver
defaults to `supervised` for a `strict` or `spec-driven` change and
`unattended` for a `lean` or `poc` change. No schema defaults to
`full-unattended`: a tier, an `autonomy:` line, a flag or a level
stated in the session chooses it, and locally only the flag keeps it.
The stop report names the level and where it came from.

## The models

In Claude Code, before the first task, resolve the models the loop's two
parts run on, from the repository root:

```bash
uv run python -m tools.agents.step_models resolve --harness claude \
    --roles implement,review
```

with the entry skill's flags appended the way its own models section
translates them, and `--change-profile <name>` where the settings
resolver printed a profile for the change (not `-`). Each line is role,
alias, model ID, effort and source; the alias is what Claude Code's
Agent tool takes as its `model`, and the effort what it takes as its
`effort`. Pass both on every subagent this loop starts: the effort is
part of the role, and a subagent started without it runs at the
session's.

Then resolve whether the loop delegates:

```bash
uv run python -m tools.agents.step_models delegate
```

It prints `auto` or `off` and its source, the person's
`.agents/models.local.toml` before the registry. Delegating is what puts
each part on its own model without anyone switching: the main
conversation cannot change the model it runs on, and a subagent can be
started on any.

- the fresh-context reviewer of step 5 runs on the resolved `review`
  model, once per review at the cadence -- not necessarily once per
  task -- whatever `delegate` says, since a review needs a fresh context
  anyway; `delegate` governs the implementer, and verify and archive
  inside a run, only;
- under `auto`, where the harness can start a subagent on a model of its
  own, the implement steps -- red, green, tick, stage -- run in an
  implementer subagent on the resolved `implement` model and effort: one
  per task under `per-task`, one per work package under every other
  cadence, in a wave as on the change branch, as [Waves](#waves) says.
  The brief carries what [the reviewer brief](task-review.md) gives a
  reviewer, the tasks it covers in place of the diff, the cadence, the
  level and the testing rules of [Per task](#per-task). The subagent
  stages each task it finishes by path and returns it uncommitted, with
  its `Outcome:`, because the commit waits for the review; the main
  conversation commits after that review. It ends early and returns, its
  uncommitted work left in the tree, on anything [Stop conditions](#stop-conditions) names and
  on any question the tasks do not settle. The main conversation keeps
  the run: it decides that question as
  [Deciding under unattended](#deciding-under-unattended) says, or stops
  at the levels that stop, parks, records, and starts the next
  implementer -- on the same work package, after a decision, with the
  decision in its brief and the instruction to stage its pending
  `decisions.md` entry with the change it decided,
  as that section requires;
- under `off`, or where the harness offers no subagent with its own
  model, the implement steps run in the main conversation, which cannot
  change the model it is already on: the loop states the `implement`
  recommendation in the same line as the cadence and the level and
  carries on.

A run reads the skills it runs inside itself -- `openspec-verify` at the
unattended end, `openspec-archive` in a full-unattended one, and
`openspec-propose` inside `openspec-ship` -- as instructions, and never
invokes them through the harness's skill tool: an invoked skill's
adapter would move the rest of the turn, the run's own orchestration
included, onto that step's model. Delegated, such a step runs in its
subagent instead.

The stop report names both models with their efforts and sources, and
whether the run delegated and why, as it names the cadence and the level.

The registry carries a third role the loop itself never runs:
the `drive` role of a `full-unattended` run, the subagent that fixes a
red check on the change's pull request. It resolves the same way, with
the same flags and the same `--change-profile`, and
[A full-unattended run after verify](full-unattended.md#driving-ci) is
where it runs.

A resolver error -- an unknown alias, role or profile -- stops the run
before the first task, naming it, rather than running on a model the
person did not ask for. Elsewhere -- with `--selected`, or where the harness
cannot choose a subagent's model -- the loop runs exactly as written below, the
reviewer inheriting the session's model.

## Waves

The same resolver call hands the loop the parallel limit: the most work
packages one run executes at the same time, from the entry skill's
`--parallel=<n>`, a limit the person stated earlier in the session
(`--session-parallel=<n>`), the change's `parallel:` line, the workflow
that applies, or a default of 3 locally and 2 online. It is 1 -- the source naming the reason -- for a
change on `strict` or `spec-driven`, and at the `supervised` and `task`
levels; the `per-task` cadence does not force it. At 1 the loop runs exactly as
[Per task](#per-task) says, one task after another on the change branch,
and the rest of this section does not apply.

Above 1, the loop runs a wave at a time:

```bash
uv run python -m tools.planning.waves next openspec/changes/<name> --max=<n>
```

prints the work packages of the next wave, in work-package order: the
first with work left, no `parked` entry, and every dependency its
`Depends:` names met, then each later such work package whose `Touches:` footprint
overlaps none already taken. A work package that declared no footprint,
or whose line is malformed, runs in a wave of its own.

Each work package of the wave runs its tasks in a git worktree of its
own, on a sub-branch `wave/<change>/WP-NNN` made from the change branch
at the wave's start, by an implementer of its own: a subagent on the
resolved `implement` model and effort. A wave needs that subagent, so
under `delegate`'s `off`, as where the harness offers no subagent, the
loop runs serially whatever limit resolved. Inside a worktree the implementer follows
[Per task](#per-task) unchanged.

Under `per-task` a wave's work package runs one implementer per task,
not one for the whole work package. An implementer stages its task by
path and returns it uncommitted, as [Per task](#per-task) says. When it
returns, the main conversation reviews that task's staged changes in the
work package's worktree -- steps 5 to 7 of [Per task](#per-task), the diff
`git diff --cached <base sha>` in that worktree, with `<base sha>` the
sub-branch's `HEAD` when the task began, and the document lister run with
`--base <base sha>` there -- fixes them in the worktree, commits the task
there with its fixes, and only then starts that work package's next task.
Under `per-wp` the work package's implementer stages its tasks one after
another, and once its last task is staged the main conversation
reviews the work package in its worktree before its merge: its staged
changes, with `<base sha>` the sub-branch's `HEAD` when
the work package began, and the work package is committed once there with
its fixes. Under `none` each work package is committed once in its
worktree, with no review; under `batch` it is committed there at its
boundary, with no review before the merge.
The work packages of a wave do not wait for one another: one work package's
review runs while another's implementer works, and the reviews follow
in whatever order the implementers return. Each review's section goes
into the change branch's `review.md`, written in the main checkout as the
rule below requires, and is committed on the change branch once, before
the wave's first merge, with the wave's `decisions.md` entries. A merged
work package needs no review after its merge: every one of its tasks, the
work package itself, or, for one parked inside the wave, its finished
tasks, has had one before it. Under `batch` the branch
is reviewed once after the run's last task, as on a serial run. Two rules bound what a sub-branch may
hold:

- it carries only the paths its tasks' `Change:` lines name, and its own
  ticks and `Outcome:` lines in the change's `tasks.md`;
- the change's `review.md` and `decisions.md` are written on the change
  branch alone, never in a worktree, because two worktrees appending to
  the same log would merge over each other.

Anything the change branch owes before the wave -- a `decisions.md` entry
not yet committed, a pending clean-review section or `-- clean` line, a
pending `stack.md` cut line -- is committed on its own before the wave
starts, so the worktrees branch from a clean tree.

When the wave's tasks are done, for each work package in work-package
order:

```bash
uv run python -m tools.planning.waves outside openspec/changes/<name> WP-NNN <path>...
```

over the paths its sub-branch changed
(`git diff --name-only <change branch>..wave/<change>/WP-NNN`). A
sub-branch that changed a path its footprint does not cover stays
unmerged. Otherwise merge it with `git merge --no-ff`: it was reviewed in
its worktree before the merge, so nothing is reviewed after it, and a
merge gives the work package no range to review. A merge that conflicts is aborted
(`git merge --abort`). Neither case fails the run: that work package runs
again serially from the change branch once the wave is over, and the stop
report names it with the reason.

The wave then passes one boundary validation: every `Validate:` command of
its work packages, rerun in one invocation, as
[At a boundary](#at-a-boundary) says for a single work package. Once a
work package is merged, its worktree is removed
(`git worktree remove`) and its sub-branch deleted; a sub-branch is never
pushed, and the change branch is what a push at a boundary pushes.

Where the harness offers no subagent with worktree isolation, the loop
runs serially whatever limit resolved, and says so in the stop report.

### How a wave stops

A wave is one boundary, so a run at the `workpackage` level covers one
wave and stops once it is reviewed, merged and validated.

A blocker that parks one work package (the three under
[Blockers that park under `unattended`](#blockers-that-park-under-unattended))
parks it inside the wave, and the serial rule holds in the worktree,
step by step. First, as the serial rule's step 1 says, a path the
unfinished task also changed goes into the stash whole, and the finished
tasks whose work it holds are unticked, their `Outcome:` lines kept. Then
the remaining finished tasks are committed in the worktree with that
untick, `tasks.md` staged by path: under `per-wp` they are first reviewed
in its worktree as a scope of their own -- their staged changes on top of
the sub-branch's `HEAD` when the work package began -- and committed with
their fixes, so nothing unreviewed is merged; under the other cadences
they are committed as
[Parking under unattended](#parking-under-unattended) says. The
unfinished task's changes are then stashed, the other finished tasks are
merged with the rest of the wave, the `parked` entry, with its
`Unticked:` line, is recorded on the change branch, and the wave's other
work packages carry on. Where the blocker
came in the work package's review or fix step, nothing of that work
package is committed or merged: its worktree's changes, its staged tasks included, are stashed, its
review section is not written to `review.md`, and the `parked` entry says
its review is owed. A parked work package resumes serially from the
change branch, with its scope's base the change branch's `HEAD` when it
resumed, so its review never reads the wave's other merges.

A hard stop ends the run, as it does at every level here. It starts no
new task, lets each running task finish, and merges the finished
sub-branches in work-package order -- except one whose commits hold
sensitive content, which stays unmerged and unpushed, as
[Hard stops](#hard-stops) says. The report names every worktree left with
uncommitted work, so the person can see where it is.

The stop report names the parallel limit and its source, and lists each
wave the run ran and each work package it ran serially afterwards, with
the reason -- a footprint it reached beyond, a merge that conflicted, or a
harness that isolates nothing.

## The review budget

A change that grows past what one reviewer can read is cut into layers,
each a pull request of its own. The loop measures that after each commit
the loop makes:

```bash
uv run python -m tools.planning.stack budget openspec/changes/<name>
```

It prints the reviewable lines since the base and `ok`, `warn` or `cut`.

The lines are counted from the merge base with the base branch before the
first cut, and from the later of the last cut and that merge base after
one, so lines a base-branch merge brought in count nothing; where that
merge conflicts the count is taken from the cut instead, because a
conflicted tree holds neither side. Where the command prints a note on
stderr -- it counted from the cut, so the base branch's lines are in the
number -- that count is not acted on as a cut, and the stop report names
the note.

A `warn` changes nothing but the stop report. Once it prints `cut`, the
run cuts at the next boundary whose validation passed -- the end of the
current work package, or of the current wave where one runs -- and never
inside a work package or a wave. The budget is run again on the change
branch at each boundary, after its validation, so the lines a review fix
or a wave's merges added are counted too. No cut is made at a boundary
after which no unfinished work package remains, nor while a parked work
package has finished task commits on the branch; the stop report names
the cut it deferred and why.

A cut appends its line to the change's `stack.md`, a file headed
`# Stack` whose only `- ` lines are cuts, which rides the next commit the
loop makes:

```text
- L<n> <commit> -- after <WP-NNN or the wave's work packages> -- <lines> reviewable lines
```

`<n>` counts from 1 in the order the cuts were made. `<commit>` is the
full SHA of the change branch's `HEAD` once the boundary's validation has
passed and everything the branch owed is committed -- a clean review
line, a decision entry, a wave's merges -- because that commit is the one
a layer branch will be created at, and `stack layers` refuses a commit
that is not an ancestor of `HEAD` or not after the previous cut's.
`<lines>` is the count `budget` printed at that boundary, which is also
where the next layer's count starts from.

Under `unattended` the run cuts and records the cut as a decision in
`decisions.md`, in the form and with the status
[Deciding under unattended](#deciding-under-unattended) gives: `What:`
the cut and the `stack.md` line it wrote, `Why:` the budget that called
for it. Under `supervised`, `task` and `workpackage` it stops at that
boundary instead and asks the person whether to cut. A pending cut line
rides the next commit the loop makes, and is committed on its own only
before a stash or a wave, with anything else the change branch owes.

The stop report names the budget at the stop, the note where `budget`
printed one, and every cut the run made. Submitting the stack those cuts
describe is not part of the loop: it happens on the person's request, or
at the end of a `full-unattended` run, as `change-workflow` says.

## Before starting

Refuse to start, and say why, when:

- the current branch is `main` or the remote's default branch;
- a wave worktree of this change, or an unmerged `wave/<change>/WP-NNN`
  sub-branch, is still there: name it, because its commits would be lost
  or merged twice by a run that started beside it;
- the working tree is dirty, except for what the next commit is holding:
  a pending clean-review section, a heading-only `-- clean` line, the
  section `openspec-verify` left uncommitted at an earlier run's end, a
  `decisions.md` entry, a discharge record in `tasks.md`,
  a pending `stack.md` cut line, or a `strict` work package's pending
  acceptance ticks;
- `make task-format-check` reports a finding for the folder -- a task with no
  `Change:`, `Test:` and `Validate:` cannot be run by this loop.

Otherwise, before resuming, find the last review scope the cadence owes
-- under `per-wp` a work package whose tasks are all ticked, under `batch`
the branch once every task is ticked, under `per-task` the last ticked task
-- that has no heading in `review.md` naming it: its `WP-NNN <title>`,
`the branch`, or the task's title. Under `none` nothing is owed. Run that
review first -- steps 5 to 7 of [Per task](#per-task), then that scope's
boundary -- including before reporting the run finished: a run stopped
after a scope's last task but before its review left it owing one, and the
group's boundary checks with it. That scope is already committed, so its
review reads the committed work, `git diff <base sha>..HEAD`, with
`<base sha>` the commit before the scope's first commit, and its fixes and
section make one commit. A stop in the middle of a scope, at any level,
first commits the tasks of that scope it has finished and ticked, by path,
so the tree is clean when the run resumes. The one exception is a stop for
a never-commit path or a credential-looking value in the staged work: that
stop commits nothing and unstages the offending path, leaves the rest of
the work uncommitted for the person, and the stop report says so, because
committing it would put the value into history.

A change already mid-run follows the rule from its
next scope on; its earlier review headings and commits stay as they are,
and the resume rule above finds an owed review by its heading's title as
before.

A resumed run then reads the folder's `decisions.md`, where its state
about parked work lives: it skips every work package with a `parked`
entry and every work package an unmet dependency ties to one, directly or
through another (see
[Parking under unattended](#parking-under-unattended)), and it restores a `reopened` entry's stash once -- the
apply, the drop, the `Restored:` line and the re-tick of the `Unticked:` tasks are in
[Parking under unattended](#parking-under-unattended). Then it discharges
what earlier runs deferred, and then resolves the first unticked task of a
work package it can take up.

A ticked task whose `Outcome:` holds a line beginning `Deferred:` names a
`Validate:` command an earlier run could not run (see
[In an online session](#in-an-online-session)). Before its first new task,
a run discharges each one that `tools/dev/check-available.sh '<command>'`
now reports available, locally or online: it runs the command and records
the command, its result and the date in that task's `Outcome:`, replacing
the `Deferred:` line. A command still unavailable stays deferred. A
discharge that fails is a red boundary result: it is fixed test-first and
committed like a review fix. A discharge that fails fetching a dependency is
neither a red result nor a blocker: the run cannot discharge it yet, so its
`Deferred:` line stays with its reason updated to the fetch error, and the
run goes on. The discharge record is an edit to `tasks.md` that rides the run's
next commit, the first new scope's, or is committed on its own at the
run's end where no scope follows, as when every task was already ticked.

All of this run's state lives in the ticked boxes, the folder's
`review.md` and `decisions.md`, and the Git log -- a new invocation reads
that state and resumes there, never a separate log of its own.

## Per task

1. **Red.** Write or extend the test the task's `Test:` sub-bullet names.
   Run it. A test that fails for a *different* reason than the task gives is
   a stop condition, not something to work around: the task list's model of
   the code is wrong, and a person should see that before more tasks run
   against it. A task whose `Test:` reads `none -- <reason>` skips this step.

   Under `testing: test-after` there is no red step: the task goes
   straight to step 2, and the test comes after the change (step 2
   says how). The mode is for work where writing the test first is the
   wrong discipline -- a proof of concept, an exploratory spike, glue
   code whose behavior is only known once it runs -- and it moves the
   evidence that a test discriminates from the red step to the
   reviewer, who is told the mode.

   A test that **passes on arrival may continue, under all three conditions
   below**. A later task pinning what an earlier one built is the normal case
   rather than a surprise, so green alone is not a stop -- but failing any of
   these, it is a stop condition like any other.

   - **Satisfied for the reason the task gave.** An earlier task having
     supplied the behavior is the sanctioned case. Satisfied for an unrelated
     reason -- a different guard firing on the same fixture, a fixture that
     cannot reach the branch -- means the task's own work is still undone,
     and stops exactly as a wrong-reason failure does. This is the check the
     red step was doing; nothing else recovers it.
   - **Shown to discriminate.** Perturb the behavior the task's title and
     `Change:` name -- flip the comparison, delete the guard, change the
     value under test -- and confirm the assertion fails. Perturbing the
     *inputs* instead is weak evidence: almost any assertion over data fails
     once its data moves, so it can be satisfied while the test never
     discriminates what the task was about.

     One case has no alternative. A task whose whole content is "reproduce
     published figure X" has nothing else to perturb: the figure is a constant
     and the computation already exists. There, perturb a measured input the
     figure is *specific* to, and report the perturbed figure by value -- a named
     number that moved is evidence, where "it changes" is not.
   - **Restored before step 2.** A perturbation left in the tree is staged by
     name at step 4 like any other edit, and nothing reruns the test until
     a later task or a fix touches its files, so it can ride along for
     several commits. Restore, run
     the test again, see it pass.

   Record both in the task's `Outcome:`: the reason it was already satisfied,
   and the perturbation with the failure it produced -- specifically enough
   that a reader can tell a measurement from a claim.
2. **Green.** Make the smallest change that passes the test, then clean
   up. Under `test-after`, make the task's change first, then write or
   extend the test its `Test:` names and run it: it must pass. Record in
   the `Outcome:` what the test asserts that the change made true. A test
   the task cannot write -- the behavior has no observable seam yet, or
   the fixture it needs does not exist -- is not a stop and does not
   park: the run records it as a decision (see
   [Deciding under unattended](#deciding-under-unattended); at a level
   that stops on a decision, it stops there) and goes on. Run the task's `Validate:` command, and record in its `Outcome:`
   the exact commands run and their result -- that record is the task's
   evidence, reused until its scope changes. A `Validate:` that reads
   `none -- <reason>` runs nothing. Then run the overlay's checks for the
   task: `uv run python -m tools.agents.project_overlay match <path>...` over
   the paths the task has changed, its `Change:` list and any other path it
   touched, and run each matched `check` line's commands beside `Validate:`,
   recording their results in the same `Outcome:`. A command that cannot run
   is recorded there as not run, with the reason, and is never reported as
   passed. A `match` that exits non-zero is a failed check, handled as any
   failing check. Read the `stop`, `recorded` and `strict` lines of that output
   against the hard stops above. A `judged` stop is weighed against the diff by
   its `why`, and it stands as the stop when the diff does what it names. A
   check that was not run, and whose `ci` is not `true` in
   `.agents/project.toml` (absent included), is owed to a local run, and the
   stop report names it.
3. Tick the task's checkbox.
4. **Stage.** Stage each path in the task's `Change:` list by name --
   never everything in the tree at once -- and nothing is committed yet.
   If a path outside `Change:` changed too, stage it and name it, with the
   reason, in the commit body written at step 7. Stage the ticked box and
   the task's `Outcome:` in `tasks.md`, any `decisions.md` entry an
   `unattended` run made for this task (see
   [Deciding under unattended](#deciding-under-unattended)), and on
   `strict` the task's work-package file by name when its block gained
   an `Outcome:`; those need no reason in the body. A task of a scope that is
   not yet complete leaves its staged changes in place, and the next task
   starts at step 1.
5. **Review.** Steps 5 to 7 run at the run's cadence, never after every
   task regardless: `per-task` reviews this task's staged changes here,
   `per-wp` waits for the group's last task, `batch` for the run's last
   work package, and `none` skips them. Where the cadence does not review
   here, the next task starts at step 1.

   Before starting the reviewer, the main conversation
   lists the tracked documents the reviewed diff may have made stale:

   ```bash
   uv run python -m tools.agents.doc_impact --base <base sha> \
       --path <staged path>...
   ```

   with `<base sha>` the scope's base commit and one `--path` for each
   path `git diff --cached --name-only <base sha>` lists, because the
   lister reads only committed changes, and `--term=<t>` for each term on
   the `Lister terms:` line of the
   proposal's Impact list, where the change has one. Under `batch`, whose
   first review reads committed work, the staged paths are none, and
   `<base sha>` is the merge base, or the last work package's commit for
   the second review of a fix diff. The lister's status column counts
   committed changes only, so for staged work a document
   `git diff --cached --name-only <base sha>` names is changed even where
   the lister prints `unchanged`, and the main conversation hands the
   reviewer that status with the list. The main
   conversation runs the lister, never the reviewer; where no subagent
   runs, the main conversation is the implementer itself and runs it all
   the same. Then review the diff its cadence names with a fresh context: a subagent where
   the harness offers one, otherwise a separate pass given only what
   [the reviewer brief](task-review.md) says to give it -- that diff
   (`git diff --cached <base sha>` for staged work, and
   `git diff <merge base>..HEAD` for `batch`'s first review), the lister's
   documents, the reason for each staged path outside the task's `Change:`
   list, the remaining unticked tasks, the task
   blocks of the scope, on `strict` the task's whole work package, the change's own
   documents, the overlay's `[review].priorities` and `[paths].generated`, as
   `.agents/project.toml` gives them, `AGENTS.md`, and the brief. The reviewer is read-only: it runs no build, lint or test command,
   and it makes no change. It returns findings ordered and shaped the way
   `code-review` orders and shapes them, each classed `fix` (inside
   this task's own scope) or `decide` (needs a person).
6. Write the review as a new section at the top of the folder's
   `review.md`, above any earlier sections, and stage it. It is headed
   with the date, the reviewer, the reviewed range, and the scope's title
   -- the task's under `per-task`, the work package's under `per-wp`, the
   change's under `batch`:

   ```text
   ## <date> -- fresh-context reviewer (task loop) -- <base sha>.. -- <task title>
   ```

   The range slot is `<base sha>..` under every cadence: the diff on top of
   the scope's base commit, ending in the commit this step's section is
   committed with, which does not exist yet. The title slot is the scope:
   the task's title, `WP-NNN <title>` for a work package, `the branch` for
   `batch`.

   A review with findings keeps that heading and a section under it. A
   review with no finding is recorded as its heading line alone,
   ending `-- clean`, with no body:

   ```text
   ## <date> -- fresh-context reviewer (task loop) -- <base sha>.. -- <task title> -- clean
   ```
7. **Fix, then commit.** Fix every `fix` finding of the review in one pass,
   test-first -- its own red step, then green -- stage the fixes, and rerun
   each recorded check that covers a file the fix touched. A scope is
   committed once, after its review and its fix pass: one commit carries the
   scope's changes, the fixes, the ticks and `Outcome:` lines, the review
   section or its `-- clean` line, and the `decisions.md` entries made in
   the scope. The message says what changed and why: no task number or
   change name -- both dangle once the folder is archived. Under `per-task`
   and `per-wp` the loop does not review the fix again. Under `batch` the
   first review reads the branch with every work package committed; its fix
   pass is staged, and a second review reads only the fix diff
   (`git diff --cached <last work package commit>`), is written as its own
   section, and gets one more fix pass. Both sections and both passes are
   then one commit, the fix pass after the last work package; a `fix`
   finding still open after that second round stops the run, with what is
   staged committed first. Under `none` the work package is committed at
   its boundary with no review. A review with nothing to fix commits its
   `-- clean` line with the scope; under `batch`, where no commit follows
   a clean last review, it is committed on its own at the stop.

## At a boundary

At the end of a task group, and when the run finishes, rerun the group's
`Validate:` commands whose scope changed since the commit that carries
their task: those whose task's `Change:` names a path that
`git diff --name-only <task commit>..HEAD` lists, or a later task in
that same commit names one of its `Change:` paths. A recorded pass is not
repeated only because a boundary was reached. A red result is fixed
test-first and committed like a review fix; if the fix reaches outside what
this run's tasks cover, stop instead of guessing.

Validation widens beyond those focused checks -- to `make check`, or to an
end-to-end run -- only for one of these causes, recorded with the check in
the `Outcome:` or the report:

- a focused check fails;
- the change touches paths outside its planned `Change:` lines (the
  change's own planning files aside);
- the recorded evidence cannot support the claim being made;
- the person asks.

The `strict` schema may ask for deeper checks, but
only checks of the behavior it changes, never unrelated ones. CI's `gate`
job runs `make check` on every push of a ready pull request; a report names
what it left to CI, and pending CI is not a pass.

On `strict`, once that boundary's checks have passed, tick each item of
the work package's Acceptance criteria and Definition of done that its
completed tasks met, and add an `Outcome:` note under each one met differently
or left open. The work package's commit already exists by then, so these
edits ride the next commit the loop makes, the next work package's, and are
committed on their own only before a stash or a wave, or at the run's end
where no commit follows.

## In an online session

When `CLAUDE_CODE_REMOTE` is `true`, the session may lack what a check
needs -- a Docker daemon, or a program `make setup` cannot install there.
Before the red step, run `tools/dev/check-available.sh '<command>'` for
every command the task's `Validate:` names -- on `strict`, those of its
work-package block. It runs nothing: it exits 0 when the command can run
here, and 77 with the reason when it cannot.

- **A command that exits 77 is deferred, not a stop.** Implement the task
  anyway: write its test first, run every command that is available, and
  record each unavailable one in the task's `Outcome:` as one continuation
  line, indented under the `Outcome:` sub-bullet:
  `Deferred: <command> -- <reason the check gave>`, the shape
  `docs/development/task-format.md` defines. A red step whose every command
  is deferred is recorded as not observed.
- **Only an unavailable command is deferred.** A command the check reports
  available that then fails -- a failing test, a build error -- is a
  failure, handled as any failing check. One that fails fetching a
  dependency is the missing-resource blocker below, never deferred.
- **A toolchain change is never deferred.** An unplanned one is a hard
  stop online as everywhere, and the install commands of a planned one
  are never deferred either: their install mechanics would merge
  untested. A change that grants `toolchain` makes the unplanned one a
  `decide` finding instead (see [Hard stops](#hard-stops)), never a
  deferral.
- **A boundary that widens to `make check`** runs it as written. A target
  of it that fails because a requirement `tools/dev/check-requirements.txt`
  names is missing here is deferred the same way, by its own target --
  `make <target>` -- on the boundary's last task.

The rest of the loop is unchanged online: the cadence, the reviews and the
commits. The stop report names every deferred check, and so does the pull
request a run opens.

## Stop conditions

Stop, and only ever stop, with a report -- see below -- on a hard stop, on
what the run's level stops on, or when the run is finished.

### Hard stops

These end the run under every level, `unattended` included. No level
resolves one by a decision of its own, records one in `decisions.md`, or
parks a work package for one -- a first golden, which the recorded-contract
stop sets apart, is not one of them:

- a gate the entry skill names, or a prerequisite that needs a person;
- a diff that touches a path on `AGENTS.md`'s never-commit list, or
  contains a value that looks like a credential;
- an unplanned change to a recorded contract or fixture: an edit to a
  file the tests compare byte for byte, or a re-baseline of a golden or
  another recorded expectation, that the task list never planned.
  A first golden the task list never planned is not this stop: a
  recorded file the change itself adds, whose path is absent from the
  remote's `main` -- after `git fetch origin main`,
  `git cat-file -e origin/main:<path>` fails for it, with `<path>` as
  `git diff --name-only` prints it, from the repository root. The test is
  that command, not the run's judgment. Where the fetch fails, or
  `git rev-parse --verify --quiet origin/main` resolves nothing, no file
  is a first golden and the hard stop stands: a missing ref fails the
  same command, so it never stands in for an absent path. A first
  golden is a `decide` finding at the run's level: `supervised`, `task`
  and `workpackage` stop on it, and `unattended` decides and records it
  as [Deciding under unattended](#deciding-under-unattended) says, its
  `What:` naming the path, with that section's status -- `open`, or
  `defaulted` under the `decisions` setting -- since it is not a granted
  stop. A recorded file present on `origin/main`, edited or
  re-baselined without a task planning it, stays this hard stop unless
  `grants:` names `recorded-contract`. A planned first golden or
  re-baseline is neither: its task carries it;
- a toolchain or dependency change the task list never planned, such as
  a new, upgraded or downgraded tool or dependency, a changed base
  image, or an edit to a lockfile;
- separately, and planned or not, a dependency whose license forbids
  redistribution entering the repository, an image or a lockfile, the
  other half of the same toolchain stop;
- a decision about scope, about architecture or about a compatibility
  promise, however it arrives -- as a `decide` finding, or as a question
  the run meets itself;
- a diff touching a path that a `[[stops]]` entry of `.agents/project.toml` names in its `paths`. A stop without `paths` is judged rather than matched, as step 2 says. A project stop is grantable only through the class its `grant` names: where the change's resolved grants name that class, the run handles the stop as a `decide` finding at its level, as that class is; a stop without a `grant` is never grantable;
- a diff touching a path under `[paths].recorded` in `.agents/project.toml` is covered by the recorded-contract stop, as a file the tests compare byte for byte: an edit to it or a re-baseline of it that the task list never planned is that stop, grantable only through `recorded-contract`, and the first-golden case above applies to it too;
- on a change not on the `strict` schema, a diff touching a path under `[paths].strict` in `.agents/project.toml`: planning missed the strict schema, and no grant covers this stop;
- an edit to `.agents/project.toml` that the task list never planned: no grant covers this stop, whatever the change's `grants:` line names;
- the user interrupts the run;
- a failed stash restore (see
  [Parking under unattended](#parking-under-unattended));
- under `batch`, a `fix` finding is still open after the second review
  round: the run stops with it reported as open.

A change's `grants:` line, else its workflow's `grants`, names the
classes of the stops above that a person accepted before the run:
`toolchain` (the unplanned toolchain change, and the dependency whose
license forbids redistribution), `recorded-contract` (the unplanned
change to a recorded contract or fixture), and `scope`, `architecture`
and `compatibility` (the decision of that kind). With neither set, none
is accepted; `tools.planning.change_settings resolve` prints them with
their source, `change`, `workflow <name>` or `none`. A granted class is
not a hard stop for this change: the run handles it as a `decide` finding at its level -- `supervised`,
`task` and `workpackage` stop on it, and `unattended` decides it as
[Deciding under unattended](#deciding-under-unattended) says, recording
an `open` entry whose `Why:` names the grant, `open` whatever the
`decisions` setting. A granted change to a recorded contract still explains its diff
in the commit body, as a planned one does. The other stops above -- a gate or a prerequisite, a
never-commit path or a credential-looking value, an interruption, a
failed restore, an open `batch` finding, a project stop without a `grant`, the strict-path stop and an unplanned edit to `.agents/project.toml` -- are never grantable, and
`make task-format-check` reports a `grants:` line that names one.

A scope decision about work beyond the change's promise is answered, from
`unattended` up, by the standing answer `run.scope-overflow` rather than a
grant, as [Standing answers](#standing-answers) says. No other hard stop
has one.

A credential-looking value or a never-commit path found already in a
commit, by a review or at a boundary, is the one hard stop with a
consequence beyond the stop: the run ends and pushes nothing from then on
-- online too, which overrides the push at each boundary and at the end.
The stop report says the commit must be removed before anything is
pushed. The `What:` and `Why:` lines of any entry and the stop report
never quote the value.

### Standing answers

This loop declares one standing answer, read as
[the standing answers](standing-answers.md) set out: resolve the key, act
without asking where the value is not `ask`, and print the record line it
gives. `run.scope-overflow` stands in for the scope stop above, where the run
meets work beyond the change's promise -- work the proposal, the specs and the
tasks do not name, that finishing the change would need or a task turned up:

- `ask`, the default: stop, as the hard stop above says.
- `narrow-and-backlog`: narrow the promise, put the work left out on the
  backlog, record the decision and carry on, instead of stopping.

The answer applies from `unattended` up, `full-unattended` included, and only
to work beyond the change's promise. `supervised`, `task` and `workpackage`
resolve the key with `--session=ask`, print no record line and stop as they do
without the key; so does a run under `ask`. Under `narrow-and-backlog` the
run:

- narrows the promise through `openspec-update`'s rules: it revises the
  proposal, the spec deltas or the tasks text of any unticked task, the one in
  progress included, so the work is no longer promised, and notes the
  revision;
- adds an open item for the work left out to `docs/internal/backlog.md`;
- appends an `open` entry in `decisions.md` whose `Why:` names the
  standing answer -- its key, its value and its source -- as
  [Deciding under unattended](#deciding-under-unattended) numbers it,
  `open` whatever the `decisions` setting;
- prints the record line and carries on.

On the change branch the edits ride the commit of the scope the run is in.
In a wave, the narrowing and the backlog item are written on the change branch
alone, as `decisions.md` is, and committed with the wave's records before its
first merge; a narrowing never revises the tasks of a work package running in
the same wave.
Where the work package parks afterwards, the narrowing and the
backlog item are committed with their decision entry before any stash, as
[Parking under unattended](#parking-under-unattended) step 1 commits a
pending record, so the stash never holds them. The answer touches no
ticked task, never widens the change's scope, and covers no other scope,
architecture or compatibility decision: work that is not beyond the promise
stays a hard stop. Where the change's resolved grants already name `scope`,
the grant decides it and the key is not read.

### Blockers that park under `unattended`

These stop a run at every other level with a report. Under `unattended`
they park the work package they are inside and the run carries on with
the next one (see [Parking under unattended](#parking-under-unattended)),
because the rest of the change does not depend on them:

- three attempts at the same fix have failed, the third only after one
  pass of `systematic-debugging`;
- a resource the next step needs is missing -- a service or credential an
  opt-in test needs, or an environment not synced after a lockfile change
  (`make setup`), most often. Online, a command
  `tools/dev/check-available.sh` reports unavailable is deferred instead
  (see [In an online session](#in-an-online-session)), and a deferred
  command a run cannot yet discharge stays deferred, locally as online:
  neither is a missing resource;
- a red step that fails for a reason other than the one the task gave, or
  comes back green for a reason other than the one the task gave, or
  without its `Outcome:` recording both the reason and a perturbation with
  the failure it produced (step 1 states all three conditions). Under
  `test-after` there is no red step, so this blocker does not arise; a
  test that cannot be written is a decision (step 2).

### Stops by level

- every task in the file is ticked: the run is finished -- finished only
  once no review is owed, so a run whose last scope has no review heading
  runs that review first. This ends a run under every level, and an
  `unattended` run ends as [The unattended end](#the-unattended-end) says;
- no work package the run can take up is left, because every one that
  remains is parked or depends on a parked one: that ends an `unattended`
  run as [The unattended end](#the-unattended-end) says, with tasks still
  unticked;
- a `decide` finding other than the hard stop above: any `fix` findings
  from the same review are committed first. It stops `supervised`, `task`
  and `workpackage`; `unattended` decides it (see
  [Deciding under unattended](#deciding-under-unattended));
- the review budget printed `cut` and the run reached the next validated
  boundary: `unattended` cuts and records it, while `supervised`, `task`
  and `workpackage` stop there and ask. A "cut" answer authorizes the
  `stack.md` line and nothing else -- no layer branch and no pull
  request, which are a submission and need their own request;
- `task` stops after the task it covers, `workpackage` at its work
  package's boundary, and `supervised` at both, once any review the
  cadence owes is done.

A stop ends the run. Locally, a commit made after it needs its own
request, and resuming the loop means the user starting the entry skill
again, or saying yes to `openspec-walkthrough`'s resume -- a run that does commits its tasks the same way. Online, the
session's own default in `AGENTS.md#commits-pushes-and-pull-requests` still covers commits and
pushes to its branch.

## Deciding under unattended

Under `unattended` the main conversation, not a subagent, because it holds
the run's context, resolves a question the tasks do not settle -- the
shape of a function, a message's wording, which of two reasonable
structures to use -- and a `decide` finding that is none of the hard
stops, by the most conservative option: inside the proposal's scope,
keeping every compatibility promise, and leaving every recorded contract
and fixture as it is. A question or a
finding that is one of the hard stops is not decided -- unless the
change's resolved grants name its class, when it is decided here like any
other, its `Why:` naming the grant, or it is work beyond the promise under
`run.scope-overflow`, which [Standing answers](#standing-answers) answers --
and a blocker that
parks is not decided either: each is the stop of that name. Otherwise the
run then:

- appends the next entry to the folder's `decisions.md`, numbered after
  the last one, as `## D-NNN -- <date> -- <scope> -- <status>`, with a
  `What:` line for what it chose and a `Why:` line for the finding or
  result and the reason. The status is `open`, or `defaulted` where the
  change's resolved `decisions` setting is `defaulted` -- set by its
  `decisions:` line alone, else `open` -- with the same `What:` and `Why:`
  either way. A run never writes `accepted`: that status means a person
  agreed. A granted stop and a scope overflow are the exceptions: their
  entries are `open` whatever the `decisions` setting, since a person
  reviews every decision made under a grant or a standing answer;
- stages that entry with the change it decided, so it rides its scope's
  commit. An entry whose conservative resolution changes no file rides
  the next commit the loop makes. It is committed on its own only where a
  stash
or a wave
  needs a clean tree first, or where no commit follows at the run's end, as a clean review line is. An entry is never committed on
  its own while a commit that carries it is still to come;
- continues.

The log is checked by `uv run python -m tools.planning.decisions check
<folder>` from the repository root, and a person reviews every `open`
entry before the change lands -- `openspec-walkthrough` is that review,
and `openspec-archive` refuses while an entry is `open` or `parked`.
A `defaulted` entry does not block the archive: it is the run's own
recommendation, which the walkthrough offers to review and merging
accepts.

## Parking under unattended

Under `unattended`, a blocker confined to one work package -- one of the
three under
[Blockers that park under `unattended`](#blockers-that-park-under-unattended)
-- parks that work package instead of ending the run. A hard stop never
parks. To park:

1. Before stashing, commit what a stash must not hold, by path and never
   the unfinished task's changes: a `decisions.md` entry not yet
   committed, so the stash holds neither it nor the number the parking
   entry would reuse and the parking entry takes the next free number, and
   any other record still waiting for a commit. Where the blocker came in
   a task, under every cadence but `per-task`, where the work package's finished tasks are still
   uncommitted, commit the work package's finished tasks by path in
   the same commit, so the stash holds only the work of unticked tasks. Under
   `per-wp` those finished tasks are reviewed first, as a scope of their own
   -- their staged changes on top of the work package's base commit -- and
   committed with their fixes and that review's section; under `batch` and
   `none` they are committed unreviewed, `batch` reviewing the branch at the
   end and `none` reviewing nothing. A path the
   unfinished task changed too goes into the stash whole, so the finished tasks whose work it holds are unticked, with their `Outcome:` lines kept;
   the untick is made before this commit and committed in it, `tasks.md`
   staged by path, so step 2's stash never holds it. The `parked` entry
   (step 3) names the finished tasks whose work it holds on an `Unticked:` line of its own. A review
   section whose fixes are still in progress goes into the stash, never
   into this commit, so a resume still runs the owed review (step 2
   stashes it).
2. Stash the unfinished task's uncommitted changes, so the working tree is
   clean again (see [Before starting](#before-starting)):
   `git stash push --include-untracked -m "parked: <task title>"`. A hard
   blocker met during a work package's review or fix step, after its
   tasks are ticked, parks it the same way, except that nothing of the
   work package is committed first: its staged tasks, the uncommitted
   fixes and the review section are all stashed, and the resumed run
   reviews the work package whole.
3. Append a `parked` entry to `decisions.md`, with `What:` the hard stop,
   `Why:` the reason, `Unticked:` the finished tasks step 1 unticked, as
   `Unticked: <N.M>, <N.M>` (for example `Unticked: 2.1, 2.2`; no line
   where it unticked none), and `Stash:` the stash commit's SHA, taken with
   `git rev-parse stash@{0}` right after `git stash push` (`stash@{0}`
   shifts with every later stash), followed by its message, for example
   `Stash: 1a2b3c4 "parked: <task title>"`; the entry rides the run's next
   commit, and is committed on its own only before another stash or a wave, or at
   the run's end where no commit follows.
   The entry's scope is the task's `N.M <title>` where the blocker came
   in a task, and `WP-NNN <title>` where it came in a review or fix step,
   per task or per work package: the resumed run recognizes a parking by
   those two forms only, `decisions.py` reports any other, and the scope
   decides which task dependencies the parking holds (step 4).
4. Continue with every work package that no unmet dependency ties to a
   parked one,
   to the end of the change -- not only to the end of the
   current wave. A `WP-NNN` dependency on a parked work package is unmet.
   A task dependency, `N.M`, is met once that work package's tasks up to
   and including `N.M` are ticked, even where it is parked in a later
   task, scoped `N.K <title>` with K after M, because those tasks are
   committed and the stash holds only the work of unticked tasks. A parking
   scoped to the whole work package leaves it unmet, because a review or
   fix step's stash may hold fixes to the tasks it needs.
   `tools.planning.waves next --max=<n>` applies these rules on `lean`
   and `poc`, at a limit of 1 too, and a work package an unmet dependency
   ties to a parking is skipped.

The work packages a parking holds are what
`uv run python -m tools.planning.waves held openspec/changes/<name>`
prints: each unfinished one, a tab, and the parked ones it reaches. The
stop report lists them.

A parked work package stays parked on a later run until its entry is
`reopened`; the person reopens it through the walkthrough. A resumed run
restores a reopened work package's stash with `git stash apply <sha>`, the
SHA from the `Stash:` line, then drops the stash entry whose SHA matches
(found via `git stash list --format='%gd %H'`) and adds a
`Restored: <date>` line to the entry, ticking again exactly the tasks its
`Unticked:` line names, committed with the run's next commit. A run restores only a `reopened` entry without a `Restored:`
line, so a reopened work package is restored once; the run restores the
stash and then runs the owed review when the park came during review or
fix. An apply that conflicts, or a `reopened` entry without `Restored:`
whose stash SHA no longer exists, is a hard stop that ends the run. The
run ends when no work package it can take up is left, as
[Stops by level](#stops-by-level) says.

## The unattended end

Everything this section says of `unattended` holds for
`full-unattended` too, which then goes on as
[A full-unattended run after verify](full-unattended.md) says.

When every work package of an `unattended` run is finished, the run
runs `openspec-verify` before its stop report -- under `delegate`'s
`auto`, in a subagent on the `verify` role's model and effort, resolved
like the loop's two parts with `--roles verify`, which writes the
section and returns its verdict;
a parked work package is not finished. Verify leaves its section uncommitted, as `openspec-archive`
expects. Online, the run also pushes the session's branch, unless
committed sensitive content ended the run.
Before any push to a branch with an
open pull request, it runs `make ci-covers` and removes `ci:skip` unless it
exits 0, as the change workflow's "The loop, in order" says.
A run that ends with a work
package unfinished -- parked, or cut short by a hard stop that ends the
run -- has not run verify, and its report does not call the change
finished.

## The stop report

Every stop, including "finished", reports:

- the cadence the run reviewed at and the level it ran at, each with the
  source the resolver printed: `flag`, `session`, `change` or
  `schema <name>`;
- the parallel limit and its source, each wave the run ran, and each work
  package it ran serially after a wave, with the reason;
- the review budget at the stop, the note where `budget` printed one, and
  every cut the run made;
- the models the run resolved for `implement` and `review`, and for
  verify and archive where a subagent ran them, each with its effort and
  its source, or that it ran on the session's own model: a person who
  paid for a stronger reviewer can otherwise not tell which model
  reviewed which diff;
- whether the run delegated, and the source `delegate` printed, and any
  mismatch `openspec-apply`'s model check found and did not ask about;
- every standing answer the run used, each with its key, its value and its
  source, as [the used-answers list](standing-answers.md#the-used-answers-list)
  says, or that it used none -- `run.scope-overflow` and, at the unattended
  end, any answer the skills the run reads inside itself used, such as
  `archive.spec-links` in a full-unattended archive;
- where the run stopped on a scope overflow under `ask`, the report names the
  remember offer for `run.scope-overflow`, as
  [the remember offer](standing-answers.md#the-remember-offer) sets out: an
  unattended run never asks, so the person's answer of `narrow-and-backlog`,
  once given, is offered to remember then;
- the tasks completed this run;
- every commit made, by SHA and subject;
- any review finding still open;
- every deferred check still open, by task and command, and each one this
  run discharged, with its result;
- every overlay check a run could not run, and each check it did not run whose `ci` is not `true`, owed to a local run, by task and command, with the reason;
- every parked work package and each one a parking holds, as
  `tools.planning.waves held` prints them;
- the reason for the stop;
- the task a new run would pick up first;
- whether the branch was pushed -- online, or locally by a
  `full-unattended` run, which pushes the branch it named -- or not;
- the entry skill's own next step (a whole-branch review, the archive
  step, and locally, unless a `full-unattended` run pushed, pushing) --
  suggested, never taken.

## What this loop never does

Amend, rebase, squash, force-push, open or merge a pull request, or stage
the whole working tree at once -- nor, locally, push. A local
`full-unattended` run's push is not the loop's: it belongs to that run's
end, which [A full-unattended run after verify](full-unattended.md)
describes. The loop never
amends, rebases or squashes a commit it made: a scope's one commit is the
only commit it makes for that scope, and a later fix goes in a commit of
its own. An entry skill or the
change workflow does each of those, and each still needs its own request
the way it always has. Online, the session's default in
`AGENTS.md#commits-pushes-and-pull-requests` covers pushing the session's own branch: push it at each boundary and at
the stop, unless the user said not to.
Before a push to a branch with an open
pull request, run `make ci-covers` and remove `ci:skip` unless it exits 0, as
the change workflow's "The loop, in order" says.

## Resources

One heavy process per task. A dependency sync, a package-workspace install
and an end-to-end run are each large enough that two together can fill a
development machine, and a full disk stops everything on it. So within one task, where the harness offers
subagents, run one implementer and then one reviewer for it, never two heavy
processes together.

A wave is the one case that runs several implementers at once, and the
parallel limit is what bounds it: that is why the default is 3 locally and 2
online rather than the number of runnable work packages, and why each
worktree -- with the environment it installed -- is removed as soon as its
work package is merged.
When the run's work is merged, delete the worktree the run worked in, where it
made one, and the `node_modules` and virtualenv it installed -- but only what
this run created.
