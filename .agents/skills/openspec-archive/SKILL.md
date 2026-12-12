---
name: openspec-archive
description: "Land a verified OpenSpec change: merge its spec deltas into openspec/specs/ and retire its change folder, only once openspec-verify has cleared the current commit with no CRITICAL finding, every task is ticked, no decision is open and, for a stacked change, every cut is an ancestor of origin/main. Offers the resulting commit and makes it only under the archive.commit standing answer. Use only when the user starts it by its command or by naming it in that turn."
metadata:
  family: openspec
  module: openspec
  role: archive
  short-description: Land a verified OpenSpec change, merging its spec deltas and retiring its folder
disable-model-invocation: true
---

# openspec-archive

Archives an `openspec/changes/<name>/` change once it is verified, so its
specification lands on `main` and its change folder is retired. Reachable
as `/opsx:archive` (Claude Code), `/opsx-archive` (Copilot) or
`$openspec-archive` (Codex), alongside its own name.

## Before archiving

Confirm the user started this skill in this turn, by its command or by
naming it -- a harness that does not honor `disable-model-invocation` can
still surface it unasked. `openspec archive` itself checks none of the
following; this skill does, and refuses, naming which check failed, unless
all five hold:

1. the change's `review.md` has a section from `openspec-verify` naming
   the current `HEAD` -- a verification against an older commit does not
   count. `openspec-verify` leaves its own section uncommitted, so read
   `review.md` from disk, not from a committed version, before comparing;
2. that section reports no CRITICAL finding;
3. every task in `tasks.md` is ticked;
4. the change's decision log blocks nothing. Run, from the repository
   root:

   ```bash
   uv run python -m tools.planning.decisions open openspec/changes/<name>
   ```

   and refuse while it names an entry, naming each one and
   suggesting `openspec-walkthrough`:
   an `open` decision or a `parked` work package
   is a judgment nobody has reviewed, and archiving it puts it beyond
   review. A `defaulted` entry, the recommendation a run took under a
   change whose `decisions:` setting is `defaulted`, does not block: the
   command does not list it, since it is open to review but not owed one,
   and the archive keeps its status `defaulted` as the record that no
   person reviewed it. A change with no `decisions.md` passes this check. A finding
   the same command prints before its list -- `decisions.md:<line>:
   <message>` -- is a malformed log, to be
   repaired by hand rather than a blocking entry, and the refusal says
   so;
5. for a change with a `stack.md`, after
   `git fetch origin main:refs/remotes/origin/main` (which updates the
   remote-tracking ref even in a single-branch clone), every cut commit
   in `stack.md` is an ancestor of the remote's `main`
   (`git merge-base --is-ancestor <cut> origin/main`): layers merge with
   merge commits, so a merged layer's cut is on `main`. When one is not,
   name which layer is unmerged and stop. A change without a `stack.md`
   passes.

## Model

In Claude Code the turn that runs this step is already on its model: the
adapter `make agents` generates carries the `model:` and `effort:` the
default profile of `.agents/models.toml` gives the `archive` role, and
Claude Code switches to them for that turn, with no one typing `/model`.
A committed adapter cannot know the person's own
`.agents/models.local.toml` or a change's `profile:` line, so still
resolve the model `.agents/models.toml` recommends for this step. The change carries its own `profile:` line, so read the
change's settings first and pass the profile they report:

```bash
uv run python -m tools.planning.change_settings resolve openspec/changes/<name>
uv run python -m tools.agents.step_models resolve --harness claude \
    --roles archive --change-profile <the profile that printed>
```

Leave `--change-profile` off where the `profile` line printed `-`: the
change names no profile, and the person's own profile and then the
registry's default apply.

When the turn runs on another model, say so in one line --
"Recommended for archive: <alias> (<model ID>, effort <effort>); this
turn runs <its model ID, or unknown>" -- and carry on. Say it
when the turn's model is unknown too: a step that cannot tell its own
model cannot tell whether it differs, and that is the case where the line
is worth most. This skill never refuses over a model: a recommendation is
not a gate, and only the person's `/model` moves the whole session.
If the resolver fails, skip the line and carry on. In Codex or Copilot, resolve the same way with `--harness codex` or
`--harness copilot`; no adapter moves their turn, so the line compares
with the session's model. See
[Agent tooling](../../../docs/development/agent-tooling.md#step-models).

## Archiving

Once all five hold:

```bash
openspec validate <name> --strict
openspec archive <name> --yes
git status --short openspec/
```

Report what moved: the spec now under `openspec/specs/`, and the change
folder now under `openspec/changes/archive/`.

The archive is tracked, so the archive's commit carries the moved folder
beside the spec, and the change's record reaches `main` with it.

A `poc` change has no spec deltas,
so no spec moves. The ADRs a change wrote stay where they are, under
`docs/adr/`: they are where its lasting decisions are read and cited, while
the archived folder is history nothing cites.

A stacked change, one with a `stack.md` in its folder, is archived on its
top layer -- the change branch -- as any change is on its one branch;
check 5 is what holds it back while a lower layer is unmerged. The folder
and its `stack.md` are what `tools.planning.stack layers` reads to list
and submit the layers, and neither reads the archive.
Its folder reaches `main` unarchived with the lower layers and
archived with the top one; archive nothing on a lower layer's branch.

## Standing answers

This skill declares two, each read as
[standing-answers.md](../../../.agents/skills/change-workflow/references/standing-answers.md)
sets out: resolve the key, act without asking where the value is not `ask`,
and print the record line it gives.

`archive.spec-links` stands in for the question "Offer the spec links" asks:

- `ask`, the default: offer the links as that section says, and add them only
  on the user's yes.
- `add`: add the links without asking.
- `skip`: neither offer nor add them.

`archive.commit` stands in for the offer to commit the archive's result:

- `ask`, the default: offer the commit, as "What this skill does not do" says.
- `commit`: commit the archive's own result locally, without a request.

The `commit` answer covers the archive's own result only: the removal of
`openspec/changes/<name>/` and the folder moved under
`openspec/changes/archive/`, with the `review.md` section
`openspec-verify` wrote in it, the spec deltas merged into `openspec/specs/`,
and any spec link added.
It commits on the current branch, by naming those
paths and no other file -- never on `main`, and never a push, a pull request,
a merge, an amend or a rebase. On `main`, resolve the key with
`--session=ask`, so it prints no record line and the commit is offered as
without the key.

Where `archive.spec-links` or `archive.commit` resolved to `ask` and the answer
maps to another value, the skill offers to remember each answer it asked for, as
[the remember offer](../../../.agents/skills/change-workflow/references/standing-answers.md#the-remember-offer)
sets out, after its commit has been made or offered.

## Offer the spec links

Resolve `archive.spec-links` first, as above; under `skip` the rest of this
section does not run, and the skill says no link was offered. The documents that
describe the capability should link its spec rather
than restate it. Find the ones that do not yet. The proposal is now at
`openspec/changes/archive/<date>-<name>/proposal.md`; run

```bash
git fetch origin <base branch>
uv run python -m tools.agents.doc_impact --base origin/<base branch>
```

(`tools/agents/doc_impact.py`, run from the repository root against the
fetched remote-tracking ref, so a stale or missing local branch neither
skews nor breaks the diff),
adding `--term=<t>` for each term on the `Lister terms:` line of that
proposal's Impact list. Read each listed document and name every one
that describes an archived capability and does not yet link its spec,
`openspec/specs/<capability>/spec.md`. Write each link
relative to the linking document, not as that root path: from `docs/development/` it is
`../../openspec/specs/<capability>/spec.md`. No check covers a link in a document
under `docs/`, so resolve each one by hand before committing, for
example with
`test -e "$(dirname <document>)/<target without its #fragment>"`.
Under `ask`, offer to add those links,
before committing the archive, and add them only on the user's yes,
locally and online alike. Under `add`, add them without asking: the
person's recorded answer is the agreement. Never add a link without the
person's agreement: under `ask` that is a yes, under `add` the answer they
recorded. A link added under `ask`
on a yes, or under `add`, goes into the archive's own commit. With no such
document, say so and go on.

## What this skill does not do

It never revises the change's own artifacts, and never re-initializes the
project. Locally, under `archive.commit` `ask`, it does not commit the
result -- the implement-loop exception covers a running task loop only, and
archiving is not that. Offer the commit; make it only on request, the same as
any other change. Under `commit`, it commits the archive's own result as
"Standing answers" says, and does nothing else with git.
In an online session, the session's default in `AGENTS.md` covers
committing it and pushing it to the session's own branch without asking.

This skill, under `suggest.mode`, names the next command as
[the next-step rule](../../../.agents/skills/change-workflow/references/next-step.md)
sets out, unless another skill's run is reading it, and never acts on
the suggestion.
