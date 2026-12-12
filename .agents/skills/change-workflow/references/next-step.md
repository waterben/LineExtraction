# The next-step line

Every OpenSpec step ends with one line naming the command that comes next.
The rule is written here once. Each skill links this file and names
`suggest.mode`; none carries a table of its own.

## The rule

- A step resolves the mode with
  `uv run python -m tools.planning.preferences resolve suggest.mode`, from
  the repository root. Its output is the value, then its source, tab
  separated; the value is the mode.
- A step under `off` names no next command and prints no line.
- A step under `normal` names the next step in order, from the table below.
- A step under `aggressive` names the command that goes furthest without a
  stop the change's resolved settings would hit. Those settings are what
  `uv run python -m tools.planning.change_settings resolve openspec/changes/<name>`
  prints. The stops are the level's, an open or parked decision (archive
  refuses while one is open), and the refine gate. The gate is clear where
  `uv run python -m tools.planning.refine gate openspec/changes/<name>` prints
  `go` or `warn`; it stops where that prints `stop`.
- The line is one line: "Next:", the command in backticks, then a reason of a
  few words.
- A step never acts on the suggestion: it names the command and stops, and
  the person decides whether to run it.
- A skill read inside another skill's run prints no line of its own: the
  step the person started prints the one line at its end. That covers ship
  reading propose, refine and apply, apply reading
  verify and archive, a
  walkthrough resuming apply, and a
  walkthrough running update.
- Locally, where a step left the change folder uncommitted or the branch is
  `main`, the named command still stands, but the line says to commit first
  or to switch to a branch: apply refuses a dirty tree, and ship refuses on
  `main`.

For a request not yet proposed, the line names `/opsx:ship <request>` under
`aggressive` and `/opsx:propose <request>` under `normal`.

## Ship

`/opsx:ship <request>` runs `openspec-ship`, and where it runs and the tier's level decide how far it goes. Online it runs to a ready pull request, and so does a local run whose run level is `full-unattended`, which a tier whose level is `unattended` gives it and a level the person states can; at a `supervised` tier (`strict`), or at any other run level, it proposes locally
and offers the commit, or makes it under `propose.commit`, and stops there.
Where the run level is `full-unattended`, which ship hands to `openspec-apply` as `full-unattended`, starting that run is
what covers the pull request, as the full-unattended exception in
`AGENTS.md#commits-pushes-and-pull-requests` says;
the session default does not. Online, at a `supervised` tier (`strict`), the run stops where that level stops.

`/opsx:ship --autopilot <request>` is ship with
`--workflow=standard --decisions=defaulted`: `full-unattended`, so it runs to a ready pull
request locally as well as online, and its run records its own decisions
as `defaulted`, except a decision under a granted stop and a
scope-overflow narrowing, which stay `open` and are owed a walkthrough.
Merging the pull request accepts the `defaulted` ones, so no walkthrough
is owed for them.

## The table

Each step is the `openspec-<step>` skill, run as `/opsx:<step>`, and
`write-proposal` is listed too. The line names a command; the person runs it.

| Step | `normal` names | `aggressive` names |
| --- | --- | --- |
| `/opsx:explore` | `/opsx:propose <request>`, for the one change, or the first of a split | `/opsx:ship <request>` |
| `/opsx:grill` | `/opsx:refine <change>`; for a planning proposal, `/opsx:propose <proposal>` | `/opsx:apply <change>` once the refine gate is clear, else `/opsx:refine <change>`; for a planning proposal, `/opsx:ship <proposal>` |
| `/opsx:propose` | `/opsx:refine <change>`, or `/opsx:grill <change>` where the plan is still soft | `/opsx:apply <change>` once the refine gate is clear, else `/opsx:refine <change>` |
| `/opsx:refine` | `/opsx:apply <change>`, or `/opsx:grill <change>` where refine found the plan soft | `/opsx:apply <change>` once the gate is clear; otherwise `/opsx:grill <change>` or `/opsx:update <change>` for what the verdict left unsettled |
| `/opsx:apply` | `/opsx:walkthrough <change>` once a decision is open or work is parked; `/opsx:apply <change>` while tasks are unticked; `/opsx:verify <change>` when every task is ticked | `/opsx:walkthrough <change>` once a decision is open or work is parked; `/opsx:apply <change>` while tasks are unticked; `/opsx:archive <change>` when every task is ticked and `review.md` verifies the current `HEAD` with no CRITICAL, else `/opsx:verify <change>` |
| `/opsx:walkthrough` | `/opsx:walkthrough <change>` again while an entry is open or parked; otherwise the apply row's normal line where the walkthrough resumed the run, else `/opsx:verify <change>` | `/opsx:walkthrough <change>` again while an entry is open or parked; otherwise the apply row's aggressive line where it resumed the run, else `/opsx:verify <change>`, which the walkthrough's commit makes necessary again before archive |
| `/opsx:verify` | `/opsx:walkthrough <change>` where a decision is open or work is parked, checked before `/opsx:archive`; `/opsx:archive <change>` where the report has no CRITICAL; `/opsx:apply <change>` for a task it needs, `/opsx:update <change>` for an artifact | `/opsx:walkthrough <change>` where a decision is open or work is parked, checked before `/opsx:archive`; `/opsx:archive <change>` where the report has no CRITICAL; `/opsx:apply <change>` for a task it needs, `/opsx:update <change>` for an artifact |
| `/opsx:archive` | `/opsx:explore <idea>` to start the next idea, or `/opsx:propose <request>` where the request is settled | `/opsx:ship <request>` for the next request |
| `/opsx:update` | `/opsx:refine <change>` to record readiness on the revised artifacts | `/opsx:apply <change>` once the refine gate is clear, else `/opsx:refine <change>` |
| `/opsx:configure` | `/opsx:propose <request>` | `/opsx:ship <request>` |
| `/opsx:ship` | Locally, after the commit offer -- at another level, or under a "don't commit" -- `/opsx:refine <change>`. Online, and locally at `full-unattended`: the apply row's normal line where the run stopped; where a local run stopped at the archived branch, without GitHub or under a "don't push", no OpenSpec command follows: the push and the pull request are owed; at the pull request, `/opsx:walkthrough <change>` if one is owed, else the person merges and no OpenSpec command follows; with `--autopilot`, at the pull request, `/opsx:walkthrough <change>` where an `open` decision is owed or the `defaulted` ones are to be reviewed first, else the person merges, which accepts them, and no OpenSpec command follows | Locally, after the commit offer -- at another level, or under a "don't commit" -- `/opsx:apply <change>` once the gate is clear, else `/opsx:refine <change>`. Online, and locally at `full-unattended`: the apply row's aggressive line where the run stopped; at the archived, unpushed local stop, as normal; at the pull request, as normal |
| `write-proposal` | `/opsx:propose <proposal>`, or `/opsx:grill <proposal>` where the plan is still soft | `/opsx:ship <proposal>` |
