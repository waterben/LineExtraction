# A full-unattended run after verify

What a `full-unattended` run does once the task loop has finished: it
archives the change, pushes, opens the pull request, and drives that pull
request's CI to green. Everything before that point is
[the task loop](task-loop.md) run exactly as an `unattended` run runs it,
with its decisions, its parkings and its verify at the end. This file
adds what the run does before its first task -- a statement naming the
branch and, locally, a check that it can reach GitHub -- and its end, and
nothing else.

## Where it runs

Online, where `CLAUDE_CODE_REMOTE` is `true`, the session's own branch,
its push default and its pull-request tools exist. Online it runs from any
source: a change's `autonomy:` line, a tier (the registry's workflow), the
`--autonomy=` flag or a level stated in the session. Locally it runs only
from the flag `--autonomy=full-unattended`, which `openspec-ship` passes on
its hand-off and which a person's words in the turn that starts the run
are turned into. From any other source the resolver turns it into
`unattended` for a local run, the source followed by
` -- named in the run's start for a local run`, and the run ends as
[an unattended run ends](task-loop.md#the-unattended-end): a tier or an
`autonomy:` line alone never pushes a local branch.

The level is chosen, never defaulted. Starting the run by name --
`openspec-ship`, or `openspec-apply` with `--autonomy=full-unattended` --
is the request to push the session's branch, to open the change's pull
request or submit its stack, and to push the commits that get its CI
green, locally as well as online.
Online, a run at this level from any
source, a change's `autonomy:` line included, is started by its own
request. Locally, only the start by name is. It is not
a request to merge, and nothing here covers a merge, auto-merge, a force
push or a push to any other branch. The run never runs on `main`. What its
start covers is the full-unattended exception the rules state, in
`AGENTS.md#commits-pushes-and-pull-requests`.

Before its first task the run states that it will push and open a pull
request, naming the branch `git branch --show-current` prints; under
`openspec-ship` that statement is ship's, made before its hand-off. A
local run then checks that it can reach GitHub: `gh auth status` exits 0
and `git remote get-url origin` names a remote. Where either fails it
says so in the same statement and runs on, to stop as
[Without GitHub](#without-github) says.

## After verify

Once every work package is finished and `openspec-verify` reports no
CRITICAL finding and recorded no entry at its cap, the run does these in
order; a verify that recorded entries at its cap is the case "When no pull
request is opened" covers:

1. **Archive**, when `uv run python -m tools.planning.decisions open
   <change folder>` exits 0, by running
   [`openspec-archive`](../../openspec-archive/SKILL.md) -- under
   `delegate`'s `auto`, in a subagent on the `archive` role's model and
   effort, resolved as [the task loop's models](task-loop.md#the-models)
   say with `--roles archive`, which returns the archive's diff
   uncommitted. It exits 0 where only `defaulted` entries remain, or
   none: a `defaulted` entry never blocks the archive. The run's start
   counts as the request that skill checks for. The run adds no spec
   link of its own: it resolves `archive.spec-links` as
   [the standing answers](standing-answers.md) say, and adds one only under
   `add`, where the links go into the archive's commit. Under `add` or `skip`
   it prints the record line. Under `skip` it neither adds nor names a link.
   Under `ask` it adds none and names each document that should link a spec
   the change touched and does not, to list it in the pull request body:
   such a document is named, not edited.
2. **Commit** the archive.
   A change that is not archived has nothing to
   commit here: because a decision is open, it carries no proof, and its pull
   request carries no `ci:skip`. For an archived change the run first runs
   `git fetch origin main`, so the verdict's base is the `main` GitHub will
   merge with, then stages the archive, runs `make ci-verify` on it, and
   commits the staged index with the proof as a trailer:

   ```bash
   line=$(python3 -m tools.ci.evidence trailer) && git commit --trailer "$line"
   ```

   Never through `make ci-record`, because that makes an empty commit and
   the run never pushes an empty commit. The commit is the run's own,
   covered by its start. When the fetch shows `main` has moved past the
   branch, the branch is behind and the verdict says so: the run does not
   bring it up to date -- it never merges or rebases -- so `ci:skip` stays
   off and CI tests the merge.
3. **Push.** The run pushes the session's branch, and only that branch:
   the one it named before its first task, which it names again before
   the push. A local run without GitHub access, or under a "don't push",
   stops before this step, as [Without GitHub](#without-github) says.
   Before every push, this one and each that carries a CI fix, the run
   checks the branch's pull request, with
   `gh pr list --head <branch> --state all` or `gh pr view` locally, or
   through the session's GitHub tools online: where one was merged or
   closed, the run stops and asks rather than pushing, because the start's
   cover lapsed with that pull request.
   When a pull request already exists, `make ci-covers` runs first and
   sets the label before the push: `ci:skip` on at exit 0, off at any
   other exit.
4. **Open the pull request**, or reuse the one that exists. Online the
   run opens it through the session's GitHub tools. It is ready for
   review, against `main`, unless the person asked for a draft with
   `--draft`. Locally it opens it with `gh pr create`.
   A new pull request
   is opened with `ci:skip` when `make ci-covers` exits 0, and with none
   otherwise; a reused one was already labeled in step 3.
   The body names the change, the
   verify result, the checks run locally and what is left to CI,
   quoting what the `make ci-covers` verdict left to CI,
   the documents that
   lack a spec link, and every standing answer the run used, each with its
   key, its value and its source, as
   [the used-answers list](standing-answers.md#the-used-answers-list) says;
   a run that used none says so.
   The body lists each `defaulted` decision
   with its `What:` and `Why:`, and says that merging accepts them and that
   `openspec-walkthrough` can review them on the branch first; a run that
   recorded none leaves the list out.
   When a decision is `open`, the
   change stays unarchived and the
   body lists each one, and says that the walkthrough, verify and archive
   are owed before the merge.

   When the change's tasks record `Deferred:` checks (see
   [In an online session](task-loop.md#in-an-online-session)), the body
   lists each one with its task and the CI job that runs it on the pull
   request. The gate runs every target `make check` runs on a ready pull
   request; a draft runs lint and formatting only.
   An area label narrows the gate, and may leave the check out.
   A check no job runs is listed with "needs a local run". The body never
   calls a deferred check passed until a run or a CI job has run it green.

An open pull request that already exists for the branch is reused: its
draft state and its body stay as they are, and the run adds one comment
carrying its summary, with the same list of deferred checks when the change
records any, and with the documents that lack a spec link and every standing
answer the run used, and the `defaulted` decisions, as the body would.
It never opens a second one.

## A stacked change

A change with a `stack.md` is one the run never archives: a stacked
change is archived on its top layer once every lower layer has merged.
The run submits the stack only when no decision is open.

- When none is open (`decisions open` exits 0) the run submits the stack
  as the change workflow's
  [Submitting a stack](../SKILL.md#submitting-a-stack) describes. The
  run's start is the request to submit. The run drives CI only on the
  pull request whose head is the session's branch, the stack's top layer
  (see [Driving CI](#driving-ci)).
- When a decision is open the run pushes the change branch, opens no pull
  request and creates no layer branch, because a cut can still be
  changed. The stop report names the next steps: the walkthrough, verify
  and submission.

## When no pull request is opened

A run opens no pull request when a work package is parked, when a hard
stop ends the run, when verify reports a CRITICAL finding, or when verify
recorded entries at its cap. It ends as
[the unattended end](task-loop.md#the-unattended-end) describes, with the
branch pushed unless committed sensitive content ended the run (see
[Hard stops](task-loop.md#hard-stops)), and the stop report says why no
pull request was opened. A local run pushes the branch it named there
too, under its start's consent, except without GitHub access or under a
"don't push", as [Without GitHub](#without-github) and
[A "don't push" or a "don't commit"](#a-dont-push-or-a-dont-commit) say.
A person finds such a run by that report, not by a pull request.

Where verify recorded entries at its cap, as
[`openspec-verify`](../../openspec-verify/SKILL.md) does for a CRITICAL still
standing on its third pass, the run commits those `decisions.md` entries on
the change branch as a record, by path, leaving verify's own `review.md`
section uncommitted, as that skill does. It pushes the branch and opens no
pull request, as it does for a CRITICAL, and the stop report names the
entries and `openspec-walkthrough`.

## Without GitHub

A local run whose session has no GitHub access -- no authenticated `gh`,
no remote -- runs the task loop and the archive's commit as above, and
then stops: it pushes nothing and opens no pull request.
Where there is
no remote, the archive's commit skips `git fetch origin main`, and the
verdict says the base does not resolve.
Its stop report names the branch,
says whether the change was archived, and reports that the push and the
pull request are owed.
A stacked change stops at its committed branch the same way, its
submission owed.

## A "don't push" or a "don't commit"

An earlier "don't push" or "don't commit" from the person in the session
still holds during a local `full-unattended` run, one `openspec-ship`
started included: the run's start does not lift it. Under "don't push"
the run stops before the push, as [Without GitHub](#without-github) does,
with the push and the pull request owed. Under "don't commit"
`openspec-ship` does not commit and takes the local path of another
level: `propose.commit` resolved to `ask`, the commit offered, then the
stop, with no run handed on. A level the person states in the turn that
starts `openspec-ship`, such as "ship X, but supervised", is passed as
that level instead of `--autonomy=full-unattended`, so the run never
pushes.

## Driving CI

After opening or reusing the pull request, the run waits for the checks
on the pull request's head commit. It waits by the harness's subscription
to pull-request events where the harness has one, and otherwise by
re-reading the check runs; it never waits in a sleep loop. Locally it
uses `gh pr checks <number> --watch`, run in the background, for the
wait, and `gh` for the comments and the single re-run.

For each check that fails:

- A failure the change caused is root-caused first. The fix is written
  test-first by a subagent on the `drive` role's model, resolved with

  ```bash
  uv run python -m tools.agents.step_models resolve --harness claude \
      --roles drive
  ```

  adding the entry skill's model flags and, where the change settings
  resolver printed a profile (not `-`), `--change-profile <name>`, as
  [the task loop's models](task-loop.md#the-models) do for `implement`
  and `review`, and started with that role's effort as well as its
  model.
  The subagent first runs `git fetch origin main`, as the archive
  commit does; a branch `main` has moved past is behind, and the verdict
  says so. The subagent stages its fix, runs `make ci-verify`, and commits
  it with the trailer as the archive commit does, never through
  `make ci-record`, then returns the commit.
  The run, not the subagent, pushes it. The push is covered by the run's
  start. Each fix commit is a commit of its own, unreviewed and not a
  review scope, and it follows the task loop's
  [hard stops](task-loop.md#hard-stops): a credential-looking value and
  everything on the never-commit list are hard stops, and the run never
  pushes after committing sensitive content.
  Before it pushes, the run runs
  `make ci-covers` and sets the label: `ci:skip` on at exit 0, off at any
  other exit.
- The run ends after three failed attempts at one check. It ends too
  when a check is red on `main` too: the change did not cause it and the
  run cannot fix it. Either way the run leaves one comment on the pull
  request naming the check and why the run stopped.
- For a stack, only the top layer's pull request, whose head is the
  session's branch, is driven. A red check on a lower layer's pull
  request ends the run with one comment on that layer's pull request
  naming the check. Fixing it is updating the stack, which the person
  requests as the change workflow describes.
- A check is re-run at most once, and only when its job died before any
  test ran.

A draft here runs only lint and formatting unless it is labeled `ci:full`
(see `docs/development/ci.md`), so
a green draft is not a full pass: a run that opened its pull request as a
draft says in the body and the end message that the full gate has not
run, and that marking the pull request ready runs it.

The run never skips, disables or quarantines a test, never pushes an
empty commit, never closes and reopens the pull request, never merges it
and never enables auto-merge. What the loop never does otherwise is in
[What this loop never does](task-loop.md#what-this-loop-never-does).

## The end

The run ends when every check on the pull request's head is green. It
sends one message to the person naming the pull request and any decision
still open. Its stop report is
[the loop's](task-loop.md#the-stop-report), plus the pull request's link,
its state and the CI result.
