# <Title: what the change gives, in a few words>

Status: draft <!-- draft | ready for planning -->

## Summary

Two or three sentences: what is proposed and why, as a person deciding
whether to read on needs it.

## Problem

What is wrong or missing today, who it affects, and why now. A symptom
with its evidence beats a general claim.

## What the repository has today

What the code, its specifications and the tracked documents already do
in this area, each claim with its evidence as
`path:line`. Keep what the code shows apart from what is assumed, and
mark each assumption as one.

## Options considered

### Option A: <name>

What it is, what it costs, what it risks, and what in the repository
already supports or resists it. Two to four options; doing nothing is an
option when it is a real one.

### Option B: <name>

## Recommendation

The option recommended and the deciding reasons, in a short paragraph.
Name what would change the recommendation.

## Scope and non-goals

- In scope: what the change delivers.
- Not in scope: what it deliberately leaves out, and where that goes
  instead, if anywhere.

## Risks

Each risk with what would show it early and how the plan limits it:
compatibility, data, security, a recorded contract or golden fixture, a
toolchain change.

## Open questions

Numbered, each with the recommended answer, so a reviewer can accept or
change it in place. Write `None.` when nothing is open.

1. <question> -- recommended: <answer>, because <reason>.

## Next step

- Shape: one piece of work fitting one branch and one pull request, or
  an ordered split, each step with what it delivers and what it depends
  on.
- Size and risk: the signals that say how heavy the planning and the
  model behind it need to be -- how many steps, how much new behavior,
  any migration, recorded contract or compatibility promise.
