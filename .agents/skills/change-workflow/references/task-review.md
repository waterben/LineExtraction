# The task loop's reviewer brief

What a fresh-context reviewer is given, in [the task loop](task-loop.md)'s
step 5, and what it returns. See [the change workflow](../SKILL.md) for the
loop this document is one step of, and
[`code-review`](../../code-review/SKILL.md) for the priorities this
reuses rather than restates.

## What the reviewer receives

Exactly this, and nothing else from the working session that produced the
work:

- the diff its cadence names, of a scope that is staged and not yet
  committed, `git diff --cached <base sha>`, with `<base sha>` the commit
  `HEAD` was when the scope began, whatever a stop committed inside the scope
  since. That is one task under `per-task` and one work package under
  `per-wp`, whose section covers the scope as a whole.
  In a wave the same
  diff is read in its worktree before its merge, with `<base sha>` the
  sub-branch's `HEAD` when the task or work package began; nothing is
  reviewed after a merge.
  A work package that was parked and resumes is a
  scope whose base is the change branch's `HEAD` when it resumed. Under
  `batch` the first review reads the branch against its merge base,
  `git diff <merge base>..HEAD`, because every work package is already
  committed, and the second reads only the fix diff staged on top of the
  last work package's commit, `git diff --cached <last work package commit>`;
  `<base sha>` is the merge base for the first review and the last work
  package's commit for the second. A review owed by a scope that is already
  committed, which a resumed run runs first, reads `git diff <base sha>..HEAD`,
  with `<base sha>` the commit before the scope's first commit;
- the document lister's output for that diff: the tracked documents
  that name a changed path, a changed skill or a recorded term, plus the
  nearest `README.md` and `ARCHITECTURE.md` of each changed path.
  `tools/agents/doc_impact.py` is run by the main conversation with
  `--base <base sha>`, one `--path` for each staged path, and the
  change's own terms where it has them -- the reviewer does not run it.
  The lister's status column counts committed changes only, so the main
  conversation hands the reviewer the staged paths as changed, whatever the
  column prints for them;
- the reason for each staged path outside the task's `Change:` list, which
  the commit body will carry, as the main conversation will write it;
- the remaining unticked tasks of the change, with what each one changes;
- the task blocks it implements, from the change's `tasks.md`, or on the
  `strict` schema from the change's work-package file: the one task under
  `per-task`, every task of the scope under `per-wp` and `batch`;
- on `strict`, that work package itself: its scope, out of scope,
  constraints and its Acceptance criteria, which the task must not
  contradict;
- the change's own documents (the proposal, the design, the spec delta);
- the change's testing mode, `tdd` or `test-after`, as the settings
  resolver printed it;
- the overlay's `[review].priorities` and `[paths].generated`, as `.agents/project.toml` gives them: the main conversation reads that file and hands over these two lists, and the reviewer does not read it;
- `AGENTS.md`;
- this brief.

It is read-only: it runs no build, lint or test command, applies no fix, and
makes no commit.

The scope is committed once, after its review, so the diff legitimately
carries more than the task's own `Change:` files: its own checkbox in the change's `tasks.md`, ticked; on `strict`, an `Outcome:`
note in its own block of the work-package file; the `Outcome:` lines of the
scope's tasks; that review's own section or its `-- clean` line; in `batch`'s
second review, the first review's staged section; and, on a
run at `unattended`, an entry in the change's `decisions.md` recording a
judgment the run made for itself. None is a finding by itself;
[the task loop](task-loop.md) commits them together with the task's changes by
design. The review is headed with the range `<base sha>..`, ending in the
commit that adds the section. For a serial `per-task` or `per-wp` scope, the
commit that adds the section is the reviewed work with its fixes, so a reader
finds the fixes in that commit and not in one of their own. Elsewhere it is
not:
in a wave the work and its fixes are committed on the sub-branch and the
section on the change branch before the wave's first merge;
under `batch` the
work packages were committed at their boundaries and the section rides the
fix-pass commit; for an owed review the scope was committed earlier, and its
fixes and section make one later commit.

## What it checks

`code-review`'s own priority order, scoped to this one scope:

1. correctness, data loss, unsafe commands or files, authentication or
   authorization, secret exposure;
2. a weakened assertion -- a golden, a recorded expected value or a
   threshold relaxed, or a test narrowed, instead of the cause being fixed;
3. a quantity renamed or reinterpreted: an adapter writing one measure into
   a field named for another, or logic moved behind a boundary that was
   meant only to translate;
4. a behavior change with no characterization, golden, contract, or
   regression test ahead of it;
5. a boundary violation: an import that reaches into another package by
   position instead of by name, a hand-edited derived file (`.claude/` or
   any other generated copy), a hand edit under `[paths].generated` in
   `.agents/project.toml`, or a second implementation of something a
   shared module or contract already defines;
6. a maintainability problem with a concrete future failure mode;
7. a green-on-arrival task's `Outcome:`, where the task has one: that it names
   the reason the task was already satisfied and a specific perturbation with
   the failure it produced, rather than asserting the test is not vacuous. The
   reviewer cannot re-run the measurement, being read-only, but it can tell a
   reported measurement from a claim -- and that `Outcome:` is the only thing
   standing where the red step would have been.
8. under `testing: test-after`, where no red step ran: that the test the
   task's `Test:` names would fail without the change -- read, not run:
   the assertion depends on what the change made true, not on something
   that already held. A test that would pass on the code before the
   change is a `fix` finding.
9. the overlay's `[review].priorities` in `.agents/project.toml`, after items 1
   to 8, in the order the file lists them, each classed as the items above
   are.

## What it returns

Each finding, classed one of two ways:

- **`fix`** -- inside the scope just reviewed: a bug the task's
  own test should have caught, a missed edge the task's `Test:` implies, a
  leftover debug line, a broken import the task introduced. The loop fixes
  these test-first and commits them with the scope. A listed document
  that still describes behavior the reviewed diff changed is a `fix`
  too, unless a later, still-unticked task of the same change already
  plans to update it: that one is not a finding.
- **`decide`** -- needs a person, because it is not a call the loop should
  make on its own: a scope or architecture change, a compatibility promise
  broken, an unplanned change to a recorded contract or fixture -- such as
  a golden re-baseline the task list never planned -- or a toolchain change.
  The loop stops and reports it rather than guessing.

Two examples of each:

- `fix`: a task's new function raises on an empty list the task's own test
  never covers, but the task's stated behavior clearly requires it to handle
  one. `fix`: a staged path lies outside the task's `Change:` list and the main
  conversation handed over no reason for it.
- `decide`: a task's parser change makes a golden fixture's comparison fail,
  and the easiest route is to re-approve the golden. `decide`: a task meant to
  be a one-line adapter change turns out to require the core logic to read
  a field the adapter's interface does not promise.

A review with no findings says so plainly and still gets its own section in
`review.md`, dated and headed the way [the loop](task-loop.md) describes.
