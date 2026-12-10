# Standing answers

A standing answer is a preference that stands in for a question a skill asks
every time. The lookup is written here once. Each skill that has one links
this file and declares its own key, with each value the key accepts and what
each value does; none carries a lookup of its own.

## The lookup

- Before it asks the question, a skill resolves the key with
  `uv run python -m tools.planning.preferences resolve <key> [--session=<value>]`,
  from the repository root. Its output is the value, then its source, tab
  separated.
- The key resolves to the first source that sets it: a value stated in the
  session, then `.agents/preferences.local.toml`, then
  `.agents/preferences.toml`, then `ask`. The source prints as `session`,
  `local`, `tracked` or `default`.
- `--session=<value>` is the value the person stated this session, if they
  stated one. Without a statement the skill passes no `--session`.
- A "don't commit" in the session holds for the rest of the session, as
  `AGENTS.md#commits-pushes-and-pull-requests` says, until the person lifts it. While it holds, "don't commit"
  in the session resolves every `commit` key to `ask`: `archive.commit`,
  `walkthrough.commit` and `propose.commit`, each resolved with
  `--session=ask`, so the skill offers the commit as it does without the key.
  A "don't push" says nothing about these keys.
- Where the declaring skill's own limit excludes the case -- a `commit` key on
  `main`, or a level the declaring skill names as outside its key -- the skill
  resolves the key with `--session=ask`, as "don't commit" does: it prints no
  record line and asks as it does without the key.

## Acting on the value

- Where the value is not `ask`, the skill acts on it without asking and
  prints one record line, which
  `uv run python -m tools.planning.preferences record <key>` prints, given the
  same `--session` as the lookup. The line has the shape
  standing answer `<key>` = `<value>` (`<file>`), where the file is the one
  that set the value; for a value stated in the session it reads
  `stated this session`. The command prints nothing for a key that resolves to
  `ask`.
- Where the value is `ask`, the skill asks exactly as it does without the key.
  No record line is printed, because no answer was used.
- A `commit` answer covers that skill's own result only and never applies on
  `main`. It covers no push, no pull request, no merge, no amend, no rebase
  and no other file.

## The remember offer

Where the key resolved to `ask` and the skill asked, and the person's answer
maps to a value other than `ask` -- a yes to the commit offer is `commit`, a
yes to the spec links is `add`, a no to them is `skip` -- the skill offers
"remember this for the repository?" once, at the end of its step, after any
commit it makes or offers -- so a tracked edit is never swept into that
commit -- and, where the step resumes a run, after the resumed run's stop
report.

- A yes runs
  `uv run python -m tools.planning.preferences remember <key> <value>`, from
  the repository root, which writes `.agents/preferences.local.toml`: the
  person's own file, which no one else sees.
- The skill writes the tracked `.agents/preferences.toml` only where the
  person says the answer is for the repository, and then by editing that file
  and nothing else. It leaves that edit uncommitted: a `commit` answer never
  covers it, and the person decides what becomes a commit. The edit leaves the
  tree dirty, so `openspec-apply` refuses to start until the person commits or
  reverts it, and the skill says so when it makes the edit.
- The offer is never offered where the value came from a standing answer
  already, and never for a key outside the skill's own declaration. An answer
  that maps to no value, or to `ask`, gets no offer.
- A no, or no reply, writes nothing, and the skill asks again next time, as it
  does without the key.

## The used-answers list

A run that acts on a standing answer reports it where its result is read. A
run's stop report lists every standing answer the run used, and a
full-unattended run's pull request body lists every standing answer the run
used. Each entry gives its key, its value and its source, the same three the
record line carries, and a run that used none says so.

## Answers that are never offered

No standing answer covers, and none is ever offered for, a push, a pull
request, a merge, a credential-looking value, a never-commit path, a gate or
a prerequisite. No standing answer answers a push, a pull request or a
merge: each needs its own request, or the session rule
`AGENTS.md#commits-pushes-and-pull-requests` states.
A credential-looking value, a never-commit path, a gate and a prerequisite
are hard stops no grant covers. `make preferences-check` rejects
a key that would, so a skill never declares one.
