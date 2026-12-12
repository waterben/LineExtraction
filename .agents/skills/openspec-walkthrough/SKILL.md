---
name: openspec-walkthrough
description: "Go through an OpenSpec change's open decisions and parked work packages in decisions.md with the person, one at a time, and offer its defaulted ones, recording each answer: accepted, changed (with a new task from openspec-update), or reopened, then resumes the run once nothing is open or parked and work is left. Never decides for the person and never archives. Use only when the user starts it by its command or by naming it in that turn."
metadata:
  family: openspec
  module: openspec
  role: walkthrough
  short-description: Review an OpenSpec change's open decisions and parked work packages with the person
disable-model-invocation: true
---

# openspec-walkthrough

Reviews, with the person, every judgment an unattended run made on an
`openspec/changes/<name>/` change, so no `open` or `parked` entry reaches
`main` unreviewed, and a `defaulted` entry reaches it as the run's own
recommendation, recorded as such, which merging accepts. It reviews decisions scoped `proposal` -- the questions answered while the
change was written -- and decisions scoped `verify`, which `openspec-verify`
records at its cap, like any other open decision. Reachable as
`/opsx:walkthrough` (Claude Code), `/opsx-walkthrough` (Copilot) or
`$openspec-walkthrough` (Codex), alongside its own name.

## Before starting

Confirm the user started this skill in this turn, by its command or by
naming it -- a harness that does not honor `disable-model-invocation` can
still surface it unasked.

Resolve the change: the name the user gave, or the only folder under
`openspec/changes/` besides `archive/`; with several, ask which. A change
a run already archived on this branch -- past its `defaulted` entries,
which do not block the archive -- has no folder there. With no name
given and no open folder besides `archive/`, find the folders archived on
this branch.

List them with:

```bash
git fetch origin main
git diff --name-only --diff-filter=A origin/main...HEAD -- 'openspec/changes/archive/*/.openspec.yaml'
```

One match is the change; with several, ask which; with none, say there
is nothing to review and stop. Find the change's archived folder by its
exact name, never by a `*-<name>` glob that would also match a longer
name ending in it, and its archive commit, the one that added its
`.openspec.yaml` there:

```bash
ls -d openspec/changes/archive/[0-9][0-9][0-9][0-9]-[0-9][0-9]-[0-9][0-9]-<name>/
git log -1 --diff-filter=A --format=%H -- <archived folder>/.openspec.yaml
```

When it prints no commit, the archive was never committed: the folder was
moved in the working tree only, so there is no archive commit to check or
revert. Say so and stop; the person commits or undoes that archive first.

It is on this branch only while, after
`git fetch origin main:refs/remotes/origin/main`,
`git merge-base --is-ancestor <archive commit> origin/main` fails; an
archive already on `main` is beyond review here, so say so and stop.
Until a revert restores the open folder, as
[An archived change](#an-archived-change) says, read every
`openspec/changes/<name>` below as that archived folder, except in the one
`git log -S` command step 1 of [Walking through](#walking-through) runs.

Check the log first, from the repository root:

```bash
uv run python -m tools.planning.decisions check openspec/changes/<name>
```

and refuse while it prints a finding, naming each: an entry that does not
parse cannot be reviewed, so the person repairs the log by hand first --
the heading or line brought to the format `decisions.py` documents -- and
starts the walkthrough again. Then list what is left to review:

```bash
uv run python -m tools.planning.decisions open openspec/changes/<name>
```

It does not print a `defaulted` entry -- the recommendation a run took
under a change whose `decisions:` setting is `defaulted`, open to review
but not owed one -- so list those from the log itself:

```bash
grep -nE '^## D-[0-9]{3} -- .* -- defaulted[[:space:]]*$' openspec/changes/<name>/decisions.md
```

When neither prints an entry, say there is nothing to review and stop.

## Model

In Claude Code the turn that runs this step is already on its model: the
adapter `make agents` generates carries the `model:` and `effort:` the
default profile of `.agents/models.toml` gives the `walkthrough` role, and
Claude Code switches to them for that turn, with no one typing `/model`.
A committed adapter cannot know the person's own
`.agents/models.local.toml` or a change's `profile:` line, so still
resolve the model `.agents/models.toml` recommends for this step. The change carries its own `profile:` line, so read the
change's settings first and pass the profile they report:

```bash
uv run python -m tools.planning.change_settings resolve openspec/changes/<name>
uv run python -m tools.agents.step_models resolve --harness claude \
    --roles walkthrough --change-profile <the profile that printed>
```

Leave `--change-profile` off where the `profile` line printed `-`: the
change names no profile, and the person's own profile and then the
registry's default apply.

When the turn runs on another model, say so in one line --
"Recommended for walkthrough: <alias> (<model ID>, effort <effort>); this
turn runs <its model ID, or unknown>" -- and carry on. Say it
when the turn's model is unknown too: a step that cannot tell its own
model cannot tell whether it differs, and that is the case where the line
is worth most. This skill never refuses over a model: a recommendation is
not a gate, and only the person's `/model` moves the whole session.
If the resolver fails, skip the line and carry on. In Codex or Copilot, resolve the same way with `--harness codex` or
`--harness copilot`; no adapter moves their turn, so the line compares
with the session's model. See
[Agent tooling](../../../docs/development/agent-tooling.md#step-models).

## Walking through

Take the entries it printed, `open` and `parked` alike, one at a time in
strict `D-NNN` order. Then, where the `grep` listed any, offer to
review its `defaulted` entries too, and on a yes take them the same way, in `D-NNN` order, with the same two answers, `accepted` or
`changed`. For each:

1. Show the entry's heading, `What:` and `Why:` lines, and for a parking
   its `Unticked:` line, the finished tasks its stash holds. For a decision,
   also show the commit that carried it -- find it with
   `git log -S 'D-NNN' --diff-filter=AM --oneline -- openspec/changes/<name>/decisions.md`
   -- and the diff it decided (`git show <commit>`) where the diff helps
   the person judge. A decision that changed no file has no diff of its
   own: show its `What:` and `Why:` only -- the commit `git log -S` finds
   is just where it was recorded, and carried something unrelated. On an
   archived change this one command keeps the open path
   `openspec/changes/<name>/decisions.md` rather than the archived folder:
   the entry was recorded there, and `--diff-filter=AM` leaves out the
   archive commit, which deleted that path. For a
   parking on a `lean` or `poc` change, also show the work packages it
   holds, from
   `uv run python -m tools.planning.waves held openspec/changes/<name>`,
   so the person sees what reopening it would let run. Say what is not
   known; never guess a rationale.
2. Ask the person. Wait for the answer; do not move to the next entry
   before it.
3. Record the answer in `decisions.md`, editing the entry's heading status
   in place and adding a `Reviewed: <date> -- <the person's answer in a
   few words>` line to the entry:
   - a decision the person agrees with becomes `accepted`; for a `verify`
     entry, `accepted` lets the change archive with the finding as it
     stands;
   - a decision the person wants otherwise becomes `changed`; for a `verify`
     entry, `changed` adds a task, through `openspec-update`, that fixes it.
     Run `openspec-update` to add a new task that carries out the person's
     choice -- never edit a ticked task -- and make the `Reviewed:` line
     name that new task, for example
     `Reviewed: 2026-10-11 -- keep the old output; task 4.4 added`;
   - a `parked` entry becomes `reopened` only when the person says to
     reopen it; otherwise it stays `parked`, with a `Reviewed:` line
     saying it was seen and left. A reopened work package's stash is
     restored, once, by the next `openspec-apply` run: it applies the
     stash the entry's `Stash:` line names by its SHA, ticks again
     exactly the tasks its `Unticked:` line names, then adds a `Restored:` line to the entry -- say so when recording it.

When the person changes a cut decision -- a decision about where the run
cut the change into layers -- the walkthrough also edits or removes that
cut's `stack.md` line, in the same commit as the decision's review. That
is safe: no layer branch exists before submission, and a stack is
submitted only after the walkthrough. An edit moves a cut only to another
work package's or wave's boundary commit whose validation passed, never
to a task commit inside one, with its `<lines>` re-measured there: the
added plus deleted lines `git diff --numstat --no-renames` gives between
the previous cut's commit or the merge base, whichever is later, and that
commit, with the exclusions `tools.planning.stack budget` applies (it
measures only up to `HEAD`, so it cannot be pointed at a past commit);
otherwise the line is removed.

A decision the person does not answer stays `open`, and a `defaulted`
one the person does not answer, or declined to review, stays `defaulted`,
never set to `accepted`: `accepted` means a person agreed. After the last entry,
and again after any edit that could break the format, run

```bash
uv run python -m tools.planning.decisions check openspec/changes/<name>
uv run python -m tools.planning.decisions open openspec/changes/<name>
```

and report what is still `open` or `parked`, and that `openspec-archive`
refuses until none is. When a `changed` answer added a task, or a parking
was reopened, the run goes on as [Resuming the run](#resuming-the-run)
says, and `openspec-verify` runs again after it, not archive. On an archived
change where no answer is `changed`, the change stays archived, as
[An archived change](#an-archived-change) says.

### An archived change

On an archived change, record no answer until the person has answered
every entry they are reviewing.

Where none is `changed`, record them in the archived folder's `decisions.md`.
Where one is, first revert the run's archive commit:

```bash
git revert --no-commit <archive commit>
```

When the revert conflicts -- a commit after the archive edited a spec the
archive merged, or a document it linked -- list the conflicting paths
with `git diff --name-only --diff-filter=U`, run `git revert --abort`,
name those paths, and stop for the person: the walkthrough never resolves
a spec conflict itself.

It restores the open folder `openspec/changes/<name>/` and the specs as
they were before the archive, and it lands as a new commit with the
walkthrough's own edits -- never a rewrite: no reset, amend or rebase.

The walkthrough then records `changed` in the restored `decisions.md`,
beside every other answer, and the fix takes the ordinary path:
`openspec-update`, `openspec-apply`, `openspec-verify` on the new `HEAD`
and `openspec-archive` again.

Where no answer is `changed`, the change stays archived: only the
walkthrough's own commit follows, recording the answers in the archived
folder, with no `openspec-verify` or `openspec-archive` after it.

On a change not yet archived, or one whose archive a `changed` answer
reverted, the walkthrough's own commit moves `HEAD`, so a verification
made before it no longer names the current `HEAD` and `openspec-archive`
refuses: `openspec-verify` runs again on the new `HEAD` before
`openspec-archive`. The order after a run that left decisions is
walkthrough, then verify, then archive.

## Standing answers

This skill declares one, read as
[standing-answers.md](../../../.agents/skills/change-workflow/references/standing-answers.md)
sets out: resolve the key, act without asking where the value is not `ask`,
and print the record line it gives.

`walkthrough.commit` stands in for the offer to commit the walkthrough's
edits:

- `ask`, the default: offer the commit, as "Committing" says.
- `commit`: commit the walkthrough's own edits locally, without a request.

The `commit` answer covers the walkthrough's own edits only: the
`decisions.md` it edited, a task `openspec-update` added and what that
`openspec-update` run wrote in the change folder for it (`tasks.md`, on
`strict` the work-package file, the Revisions note in `proposal.md` or
`design.md`, and a spec delta or Impact edit it made), and a `stack.md` line it
edited for a cut decision. It commits on the current branch, by naming those
paths and no other file -- never on `main`, and never a push, a pull request,
a merge, an amend or a rebase. On `main`, resolve the key with
`--session=ask`, so it prints no record line and the commit is offered as
without the key.

The `commit` answer does not cover a commit that carries the staged revert of
an archive commit, which a `changed` answer on an archived change stages: the
revert changes `openspec/specs/` and documents outside the change folder, so
locally that commit is always offered, as under `ask`, whatever the answer:
there, resolve the key with `--session=ask`, as on `main`, so it prints no
record line, and the commit offer and the resume question are asked together,
as under `ask`.


Where `walkthrough.commit` resolved to `ask` and the person said yes to the
commit, the skill offers to remember the commit answer, as
[the remember offer](../../../.agents/skills/change-workflow/references/standing-answers.md#the-remember-offer)
sets out -- where it resumed the run, after the resumed run's stop report.

## Committing

Follows `AGENTS.md`. In an online session the session's default commits
the edited `decisions.md` (and the task `openspec-update` added) and
pushes the session's own branch without asking. Locally, resolve
`walkthrough.commit` first. Under `ask`, offer the commit and make it only
on request: a walkthrough is not a task-loop run, so the implement-loop
exception does not cover it. Under `commit`, make it without asking, as
"Standing answers" says, and print the record line. Those edits --
`decisions.md` and any task `openspec-update` added -- must be committed
before the next `openspec-apply` run, which refuses a dirty tree; a
staged revert of an archive commit goes into that same commit, never one of
its own, and locally that commit is offered even under `commit`, as
"Standing answers" says.

## Resuming the run

Once the walkthrough's own edits are committed, it resumes the run when
both hold:

- `uv run python -m tools.planning.decisions open openspec/changes/<name>`
  prints nothing: nothing is `open` or `parked`;
- `tasks.md` still has an unticked task -- a parking reopened, or a task
  a `changed` answer added.

It then reads `openspec-apply`'s `SKILL.md` and runs it on the change in
this same turn, as written: its checks, the resolver, the refine gate,
the model check and the loop, at the level the change resolves to --
the walkthrough passes no level of its own, with one exception. Where
that level is `full-unattended`, it passes `--autonomy=unattended` and
says so: starting a `full-unattended` run is the request to open a pull
request or submit a stack, and a person who asked for a walkthrough did
not make it. The person can start `openspec-apply` at
`full-unattended` themselves. It never invokes it:
invoking a skill switches the turn's model, which is why a run reads,
rather than invokes, every skill it runs inside itself, as
`openspec-ship` does.

- Online, it resumes without asking: the session's default covers the
  run's commits and pushes. A person who said in the session not to
  resume, or to stop after the walkthrough, is not resumed on.
- Locally, under `ask`, it asks once, in the same question as its commit
  offer -- commit the walkthrough and resume the run, commit only, or
  neither. A yes to resuming covers that commit and is the start of the run,
  so the implement-loop exception in
  [the rules](../../../AGENTS.md#commits-pushes-and-pull-requests) covers the
  commits the run makes as it does when the person starts `openspec-apply`. A yes to the
  commit alone commits and stops.
- Locally, under `commit`, the walkthrough has already committed its edits,
  so it asks the resume question alone, without a commit offer: resume the
  run, or stop. A yes is the start of the run, as above; a no leaves the
  commit made and names the next step.

It does not resume while an entry stays `open` or `parked`, when every
task is ticked, or when the person declines; it names the next step
instead: `openspec-apply` where work is left, `openspec-verify` then
`openspec-archive` where none is -- except on an archived change with no
`changed` answer, which stays archived, as
[An archived change](#an-archived-change) says. A resumed run ends with the
loop's own stop report, which names what follows it.

## What this skill does not do

It never decides for the person: a recommendation is labeled as the
skill's, and the status recorded is the person's answer. It never accepts
an entry nobody answered, and never reopens a parking on its own. It never
reviews code -- that is `openspec-verify` and `code-review`:
it never edits a ticked task, and never archives.

This skill, under `suggest.mode`, names the next command as
[the next-step rule](../../../.agents/skills/change-workflow/references/next-step.md)
sets out, for the resumed run too, and never acts on the suggestion.
