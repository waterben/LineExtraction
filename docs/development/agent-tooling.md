# Agent tooling

How this repository's agent instructions are organized, why the layout is what
it is, and what the contract tests enforce.

Two files state the rules themselves and are the authority over this page:

- [`AGENTS.md`](../../AGENTS.md) — harness-neutral. Read natively by GitHub
  Copilot and Codex, and imported by `CLAUDE.md`.
- [`CLAUDE.md`](../../CLAUDE.md) — a *delta* over `AGENTS.md`, not a copy. Line 3
  is `@AGENTS.md`; everything after it is a rule an agent is the likeliest author
  to break, with the reason it gets broken.

Where this page and a skill say the same thing, the skill is the authority: this
page explains and shows, the skill instructs.

## Why `.agents/skills` is canonical

`.agents/skills/` is the single source for every skill. Copilot and Codex read it
directly. Claude Code does not — it reads only `.claude/skills/` — so that tree
is **generated** from the canonical one by
`tools/agents/generate-claude-adapters.sh`.

The alternative, maintaining the same skill twice, fails in one specific way: the
copies drift, and the drift is invisible because each harness only ever reads its
own. Generation plus a byte-for-byte contract test makes that impossible instead
of merely discouraged.

## The adapter form

One pointer per skill, whatever its file count:

```markdown
---
name: openspec-propose
description: "Turn a feature request into a strictly valid OpenSpec change…"
metadata:
  family: openspec
  module: openspec
---

Follow the attached canonical openspec propose skill:

@../../../.agents/skills/openspec-propose/SKILL.md
```

Three details matter more than they look:

- **The whole frontmatter block is copied verbatim.** The generator does not
  reconstruct it from `name` and `description`, because doing so would silently
  drop `disable-model-invocation` for a user-invoked skill, leaving its Claude
  Code mirror model-invocable while its canonical source is not.
- **A step's model is added, not copied.** A skill whose frontmatter
  names `metadata.role` -- a role of `.agents/models.toml` -- gets two more
  lines in its Claude adapters, its skill adapter and its command alike:
  the `model:` and `effort:` the registry's default profile gives that
  role. Claude Code runs the rest of the turn that invokes the skill on
  them, which is what puts `/opsx:propose` on its own model in a session
  running another. The canonical frontmatter never carries them -- the
  contract test fails one that does -- because a model is a fact the
  registry defines, and a registry edit is followed by `make agents` like a
  skill edit.
- **A skill's `references/*.md` files are never copied.** They stay in
  `.agents/`, and the canonical `SKILL.md` links them as
  `../../../.agents/skills/<name>/references/<file>.md`. Because
  `.agents/skills/<name>/` and `.claude/skills/<name>/` sit at the same depth,
  that one path resolves identically from either tree. A bare
  `references/rationale.md` link would resolve only from `.agents/` and dangle
  for Claude Code.

Every skill of the OpenSpec family (`metadata.family: openspec`) also gets
two thin command adapters, generated the same way:
`.claude/commands/opsx/<short>.md` and `.github/prompts/opsx-<short>.prompt.md`,
`<short>` being the skill's name without its `openspec-` prefix. They give
`/opsx:propose` in Claude Code and `/opsx-propose` in Copilot; Codex reaches
the same skill as `$openspec-propose` without one. A command or prompt
carries a `description`, taken from the skill's
`metadata.short-description` where it has one and from its `description`
otherwise, since a slash-command picker shows one short line, and, for a
skill naming `metadata.role`, the `model:` and `effort:` lines its skill
adapter carries.

## Regenerating

```bash
make agents         # regenerate the adapters from .agents/skills
make agents-check   # assert the committed adapters reproduce, and the contracts hold
```

`make agents-check` is inside `make check`, and CI runs it first, so a stale
adapter fails the gate. Run `make agents` first if you touched a skill. A
`pre-commit` hook runs the skills contract on any commit that touches
`.agents/skills/` or `.claude/`.

The generator is idempotent. With `--check` it writes nothing: it generates
into a scratch directory, compares that with the committed trees, and exits 1
naming every adapter that is stale, missing or orphaned. It takes
`--agents-dir`, `--claude-dir`, `--commands-dir` and `--prompts-dir` together
so the contract test can run it against a fixture tree, with `--registry`
for a fixture model registry, and `--workflow-registry` and
`--commands-root`, given together, for a fixture's workflow commands. It also sweeps
orphaned adapters whose source skill was deleted, so a retired skill does not
keep answering in a harness.

The generator also owns three `env` keys of `.claude/settings.json`,
`ANTHROPIC_DEFAULT_OPUS_MODEL`, `ANTHROPIC_DEFAULT_SONNET_MODEL` and
`ANTHROPIC_DEFAULT_HAIKU_MODEL`, and nothing else in that file. They pin an
alias any of whose IDs the registry avoids (see Step models below). The generator
writes them through `tools/agents/step_models.py settings`, and its `--check`
reports a missing, different or unwanted one among the stale adapters.
`--settings` points the generator at another settings file. A fixture run,
one given a directory flag, touches no settings file unless `--settings`
names one. A `make agents` run then goes on to the scaffold's `sync`, which
rewrites `permissions.allow` in the same file. The two keep each other's keys and write the same JSON form: two-space indentation and a
trailing newline.

The settings step warns where `.claude/settings.local.json`, beside the
project file, or the user settings file (`settings.json` in
`$CLAUDE_CONFIG_DIR`, else `~/.claude`) sets one of the three keys to another
value, or sets one the project does not pin. The warning names the file and
the key. It is printed under `--check` and on a writing run, and it never
changes the exit status.

## Which module owns a skill

Every canonical skill names the module that owns it in its frontmatter, as
`metadata.module`: `agents` for the generic workflow skills, `openspec` for
the OpenSpec family, and a stack's own name, such as `python`, for a skill
that only makes sense with that stack. Harnesses ignore metadata they do not
know. The scaffold reads it: a module that is switched off takes its skills
with it, and the adapters are regenerated from what is left
when the repository is updated.

A skill that covers every stack, such as `formatting`, keeps one body that
names `make` targets, with the stack-specific paragraphs between
`<!-- module:begin <module> -->` and `<!-- module:end <module> -->`
markers, so a repository without that stack gets the skill without those
paragraphs.

## What the contract tests enforce

`tools/agents/tests/skills_contract_test.sh`:

- every skill's frontmatter is valid, its `name` equals its directory and no
  name is used twice;
- every skill names its owning module in `metadata.module`, and a member of
  the OpenSpec family names `openspec`;
- the adapter trees mirror `.agents/skills`, each adapter a pointer only, and
  the generator reproduces the committed trees byte-for-byte, through
  `--check` too;
- every sibling link in a `SKILL.md` uses the `../../../.agents/skills/` form
  and names a file that exists;
- every link inside a `references/*.md` resolves from *its own* directory and
  stays inside the skills root (links inside fenced blocks are exempt, because
  a fenced template is copied elsewhere);
- any `*.sh` a skill ships is under ShellCheck in the Makefile.

`make skill-refs-check`, inside `make test`, goes beyond links. It reads the
code spans and fenced blocks of the skills, `AGENTS.md`, `CLAUDE.md`,
`README.md` and the guides under `docs/` -- not `docs/internal/`,
`docs/planning/`, `docs/proposals/` or `docs/untracked/`, which write plans
and outputs -- and fails on a `make` target the Makefile does not define, a
Bazel label whose package has no `BUILD.bazel`, and a path under a tracked
top-level directory that is not in the tree. A placeholder, a `*.local.*`
file and a build output are not references, and
`tools/agents/skill_refs_exceptions.txt` lists the illustrative paths a read
document keeps. It runs in the template only: a generated repository keeps
guides that name stacks it may have removed, so there it prints a note and
passes.

`make consent-check`, inside `make test`, holds the commit, push,
pull-request and CI-run rules to one statement. `tools/agents/consent_rules.py` finds
every statement its list requires in `AGENTS.md`'s
`## Commits, pushes and pull requests` section and nowhere else in
`AGENTS.md`, fails where `CLAUDE.md` or a Markdown file under
`.agents/skills/` copies one of them, and fails where a file that acts on
the rules does not refer to the section: by a link that resolves to it, or,
in a file the skills contract keeps from linking outside the skills root,
by its backticked path `AGENTS.md#commits-pushes-and-pull-requests`, which
`change-workflow`'s `SKILL.md` keeps also where a selection without
OpenSpec removed its references. It reads the module selection from
the answers file, so a repository without OpenSpec is held to the
core statements alone. The check is
textual: it finds a deleted or a copied statement, not a paraphrase.

`tools/agents/tests/openspec_skills_test.sh` covers the OpenSpec family
specifically, discovering members by their `family: openspec` marker and holding
them to `tools/agents/tests/openspec_skills.tsv` (`name`, short name,
`user`/`auto`): every member carries the marker and is listed;
`disable-model-invocation` is present on exactly the `user` members; no
harness-specific syntax (`$ARGUMENTS`, `${CLAUDE_…}`, `AskUserQuestion`,
`TodoWrite`); no install, fetch or state-changing command. It also holds the
phrases the skills, their references and `AGENTS.md` must share,
so a procedure cannot drift from another; that the consent rules are
stated once is `make consent-check`'s. There is a fixture per rule under
`tools/agents/tests/fixture/openspec-skills/`.
`tools/agents/tests/openspec_schemas_test.sh` validates the three project
schemas against the pinned CLI.


`tools/quality/lint_contract_test.sh` holds the rest of the repository to its
own rules: the formatter exclusions honored by every tool, a tracked shell
script missing from the Makefile's list, a pin copied outside
`containers/packages/toolchain.env`, a `.claude/skills` file that is not a
pointer, a library under `python/` that imports `tools/`, and the CI
workflow's draft and label logic.
It also fails when `openspec/changes/archive/` is ignored, which would keep
every archived change out of a clone.

Frontmatter limits: `name` is at most 64 characters, lowercase with hyphens, and
**equal to the directory name**; `description` is at most 1024 characters and
double-quoted, and contains a "Use when/for/to/before/after" clause. These are
the documented editor limits — a skill that exceeds them is silently dropped
rather than rejected, which is why a test asserts them.

## The document lister

`tools/agents/doc_impact.py` answers which tracked documents a change
touches. Run from the repository root:

```bash
uv run python -m tools.agents.doc_impact --path <path> ... --term <t> ...
uv run python -m tools.agents.doc_impact --base origin/main
```

It prints one line per document, sorted by path, tab-separated: the
document, then `changed`, `unchanged` or `-`, then the terms it names --
each a path, a skill name or an extra term, or the tag
`README of <path>` or `ARCHITECTURE of <path>` where the document was
found by proximity rather than by naming anything. Both forms above may
be combined: a `--base` run takes `--path` and `--term` as well.

The documents it searches are every Markdown file under `docs/` outside
`docs/untracked/`, every `README.md` and `ARCHITECTURE.md`, `AGENTS.md`,
`CLAUDE.md`, every Markdown file under `.agents/skills/`, and the
capability specs under `openspec/specs/`, so a change that makes another
capability's spec stale is told. A change folder under
`openspec/changes/` is planning material and never counts. A path with
a directory matches on a plain mention or a relative Markdown link, and
so does a root-level manifest or lockfile -- `pyproject.toml`,
`package.json`, `pnpm-workspace.yaml`, `MODULE.bazel`, `uv.lock`,
`pnpm-lock.yaml` and `MODULE.bazel.lock` -- which prose names by file name.
Any other changed path at the repository root, such as `AGENTS.md`, counts
only through a Markdown link that resolves to it, or in a document that
itself sits at the root -- otherwise every mention of a bare `README.md`
anywhere would match it. A changed path under `.agents/skills/<name>/`
also searches for `<name>`, but only in backticks or after `skills/`,
since the bare word would match every document using it as ordinary
prose. The nearest `README.md` and `ARCHITECTURE.md` beside or above each
changed path are listed too, and the repository root's `README.md` never
is for that reason alone. With `--base`, the changed paths come from the
branch's diff and each document is marked `changed` or `unchanged`. Pass
a term beginning with `-` as `--term=--flag`; argparse rejects it as a
separate value. It exits 0 with or without a match, and 2 when a Git call
fails.

`openspec-propose` runs it and records the terms on the Impact list's
`Lister terms:` line, `openspec-update` re-runs it, the task loop hands
its output to the reviewer, `openspec-verify` grades each listed document
and `openspec-archive` offers the spec links, or adds them under
`archive.spec-links` `add` and offers none under `skip`
([Preferences](#preferences)). `openspec/config.yaml`'s
`proposal` and `workpackages` rules carry the same duty to every harness
through OpenSpec's own instructions.

## The project overlay

A repository's own rules live in one tracked file, `.agents/project.toml`,
owned by the core `agents` module. The template ships it empty, with a
commented example of each entry, and a generated repository fills it in. No
gitignored file overrides it: a personal file that removed a stop would weaken
it for one person's runs, unseen.

The file holds six things:

| Key | Holds |
| --- | --- |
| `[[stops]]` | A project's own hard stops: an `id`, a `why`, optional `paths` globs (omitted for a stop with no paths) and an optional `grant`. The grant names one of the existing classes, `toolchain`, `recorded-contract`, `scope`, `architecture` or `compatibility`, and accepts the stop in advance as a `grants:` line does. A stop without `grant` is never grantable. A stop `id` may not name a grant class or a never-granted class (`credential`, `never-commit`, `gate`, `prerequisite`). |
| `[paths]` | `strict`, paths a change touching is planned on the `strict` schema; `recorded`, paths whose files are recorded contracts, covered by the recorded-contract stop; `generated`, derived paths that are never hand-edited. |
| `[[checks]]` | Validation areas: `paths` globs, the `run` commands a change touching them also runs, a `why`, and an optional `ci`, whether a CI job runs them too. The overlay does not read `.github/ci-scopes.toml`, which narrows CI's own jobs. |
| `[review]` | `priorities`, items the task review and `code-review` add after their own order. |
| `[[surfaces]]` | The security surfaces, most valuable first: a `name`, a `why` and optional `paths`. |
| `[commands]` | How the repository runs the commands the skills name: `module`, the form a tool module runs in, and `[commands.make]`, a make target's own command. See [Commands](#commands). |

A glob is relative to the repository. It may not be empty, absolute, negated
with a leading `!`, climb out of the repository with `..`, or be written other
than in normal form (`./a`, `a/` and `a//b` are refused; `a` is not). A `paths`
list on a stop or a surface is non-empty or absent: a stop without paths omits
the key.

### The check

`make project-check` runs `uv run python -m tools.agents.project_overlay check`.
It holds the file to its keys and types, to unique stop `id`s, to the grant
classes, and to the glob rules above, printing each finding and exiting 1. A
missing file counts as empty. The target runs in `make test`.

### The matcher

`uv run python -m tools.agents.project_overlay match <path>...` prints one
tab-separated line for each entry that applies to the given paths: the kind
(`stop`, `strict`, `recorded`, `generated`, `check` or `surface`), its `id`,
glob or `name`, and the paths it matched. A `check` line ends with its `run`
commands, each as its own tab-separated column. A stop without `paths` has no
glob to match, so it is printed for every call, marked `judged`. Globs are matched by `tools.ci.scope.matches`,
the matcher the CI scopes use, so a glob means one thing across the
repository. The matcher answers only from a file that passes the check.

A skill asks the matcher rather than matching globs itself.

### Commands

The skills name commands in the template's spelling: `make <target>` for a
check or a build, and `uv run python -m <module>` for a tool such as
`tools.planning.decisions`. A repository whose command surface is different --
one that runs every entry point through Bazel and has no Makefile -- keeps the
skills as rendered and says how it spells each command in `[commands]`:

```toml
[commands]
module = "python3 {path}"

[commands.make]
check = "bazel test //..."
research-lint = "bazel run //tools/research:lint -- {DOC}"
sanitize-cpp = "bazel test --config={SANITIZER:asan} //..."
```

`module` is the command a tool module runs as, with `{module}`, its dotted
name, or `{path}`, its file (`tools/planning/decisions.py`); it maps
`uv run python -m`, `python -m` and `python3 -m`. A `[commands.make]` entry is
the command for one target, where `{NAME}` takes a `NAME=value` the skill
passes and `{NAME:default}` falls back to its default. A value goes in as
written, unquoted, as make expands a variable in a recipe, so
`ARGS=validate --strict x` fills `openspec {ARGS}` with three words. Other
words follow the mapped command, each quoted as one.

`uv run python -m tools.agents.project_overlay command -- <command>` prints
what to run: the mapped command, or the line unchanged where the table does
not map it, so asking costs nothing in a repository with an empty table. It
exits 2, naming the variable, on a `NAME=value` the mapped command does not
take or a `{NAME}` the line does not give, and 1 on a file that fails the
check. The check holds `module` to naming `{module}` or `{path}` and no other
placeholder, a target name to lowercase words joined by hyphens, and a
command to a non-empty string whose braces are all variables.

Once `[commands.make]` maps any target, `make skill-refs-check` holds the
repository to it: every `make <target>` a skill names must be one the Makefile
defines or the table maps, so a skill never sends an agent to a command the
repository cannot run. Without a table a generated repository's references
stay unchecked, as before.

### Which skills read what

| Skill | Reads from the overlay |
| --- | --- |
| `security-audit` | `[[surfaces]]`, in order. It derives surfaces from the tree only where the overlay names none, and says so. |
| `code-review` | `[review].priorities`, after its own order; a hand edit under `[paths].generated`. Run on its own, it reads the file itself and runs the matcher over the changed paths, weighing its `stop`, `recorded` and `generated` lines against the diff. |
| `code-auditor` | `[paths].recorded` and `[paths].generated`, read as fences: paths whose files are not changed by hand. |

| Skill | Reads from the overlay |
| --- | --- |
| The task loop (`change-workflow`, `references/task-loop.md`) | Each `[[stops]]` entry as a hard stop; a `[paths].recorded` path under the recorded-contract stop; a change not on `strict` that touches a `[paths].strict` path; an edit to `.agents/project.toml` that no task plans, which no grant covers. It runs each matched check's `run` commands beside a task's `Validate:`, and records a command that cannot run as not run, never as passed. |
| The task review (`references/task-review.md`) | `[review].priorities`, after its own order; a hand edit under `[paths].generated` as a boundary violation. |
| `openspec-propose` | Picks `strict` for a change whose planned paths match `[paths].strict`, refuses a tier the person named on another schema, naming the path, and lets a default tier yield to `strict`. |
| `openspec-ship` | The same yielding: without `--workflow`, its default tier gives way to `strict` on a strict path. |

## Step models

Which model each agent step runs on is set in one tracked file,
`.agents/models.toml`, and resolved by `tools/agents/step_models.py`.
This section describes how the step models are used.
The registry carries a catalog and the profiles for each harness:
Claude Code's Anthropic models, Codex's OpenAI models (Sol where Claude
has Opus or Sonnet, Luna where it has Haiku, GPT Astra where it has
Fable), and Copilot's, which offers both vendors and runs Claude's
models in its profiles. A step resolves with `--harness claude`,
`codex` or `copilot`. Only Claude Code's adapters carry a turn model;
in Codex and Copilot a step states its recommendation and runs on the
session's model unless it starts a subagent on one. Copilot sets no
effort, so its efforts are only a recommendation.

A repository generated without the `openspec` module keeps the catalogs,
the `avoid` lists and `fallback` chains, the profiles its selection keeps and
the role `explore`, which `write-proposal` runs as. An absent `delegate` reads as
`auto`; a present one must be `auto` or `off`.

**Roles and profiles.**
Each of seven profiles gives every role a model and an effort; `balanced` is
the default.

The roles are the OpenSpec steps -- `configure`, `explore`, `propose`,
`refine`, `grill`, `update`, `verify`, `walkthrough`, `archive` -- plus the
task loop's two parts, `implement` (a task's red, green, tick and stage
steps) and `review` (the fresh-context review of the diff its cadence names),
and `drive`, the subagent that diagnoses and fixes a failing check on a
full-unattended run's pull request. For Claude Code:

| Role | economy | guarded | balanced | best |
| --- | --- | --- | --- | --- |
| configure | Sonnet 5.5 | Sonnet 5.5 | Sonnet 5.5 | Sonnet 5.5 |
| explore | Sonnet 5.5 | Sonnet 5.5 | Sonnet 5.5 | Opus 5.5 |
| propose | Sonnet 5.5 | Sonnet 5.5 | Opus 5.5 | Opus 5.5 |
| refine | Sonnet 5.5 | Opus 5.5 | Opus 5.5 | Opus 5.5 |
| grill | Sonnet 5.5 | Sonnet 5.5 | Sonnet 5.5 | Opus 5.5 |
| update | Haiku 5.5 | Sonnet 5.5 | Sonnet 5.5 | Opus 5.5 |
| implement | Haiku 5.5 | Haiku 5.5 | Sonnet 5.5 | Opus 5.5 |
| review | Opus 5.5 | Opus 5.5 | Opus 5.5 | Opus 5.5 |
| drive | Haiku 5.5 | Sonnet 5.5 | Sonnet 5.5 | Opus 5.5 |
| verify | Sonnet 5.5 | Opus 5.5 | Opus 5.5 | Opus 5.5 |
| walkthrough | Sonnet 5.5 | Sonnet 5.5 | Sonnet 5.5 | Sonnet 5.5 |
| archive | Haiku 5.5 | Haiku 5.5 | Haiku 5.5 | Haiku 5.5 |

| Role | light | strong | frontier |
| --- | --- | --- | --- |
| configure | Haiku 5.5 | Sonnet 5.5 | Sonnet 5.5 |
| explore | Haiku 5.5 | Opus 5.5 | Fable 5.1 |
| propose | Haiku 5.5 | Opus 5.5 | Fable 5.1 |
| refine | Sonnet 5.5 | Opus 5.5 | Fable 5.1 |
| grill | Haiku 5.5 | Opus 5.5 | Fable 5.1 |
| update | Haiku 5.5 | Sonnet 5.5 | Opus 5.5 |
| implement | Haiku 5.5 | Sonnet 5.5 | Opus 5.5 |
| review | Sonnet 5.5 | Opus 5.5 | Fable 5.1 |
| drive | Haiku 5.5 | Sonnet 5.5 | Opus 5.5 |
| verify | Sonnet 5.5 | Opus 5.5 | Opus 5.5 |
| walkthrough | Haiku 5.5 | Sonnet 5.5 | Sonnet 5.5 |
| archive | Haiku 5.5 | Haiku 5.5 | Haiku 5.5 |


`best` keeps the judging steps on Opus 5.5 and raises the effort where judgment
decides the outcome.
`frontier` is `best` with Fable 5.1 on those steps, and it is opt-in: the
catalogs mark Fable and GPT Astra `opt_in = true`, and no step ever
recommends an opt-in model or the one profile allowed to name one.
`make models-check` fails a registry where any other profile names an opt-in
model, or where `frontier` is the default, and `init --profile` refuses it.
A step runs on Fable only because a person asked:
`frontier` named while the change was planned,
`--profile frontier` or `--set <role>=fable` on the command, an override
stated in the session, or their own local file.

`light` is for a mechanical, fully specified change.
`openspec-propose` recommends a profile once a change's tasks exist, from
what its artifacts record, unless the person or their tier named one, and
writes it as the change's `profile:` line with the reason in its Decisions.
It never recommends `frontier`.

The file is the source; the profile tables only summarize it. Its catalog
carries each model's ID, vendor and price, and a `checked` date saying
when those were last confirmed.

**Avoided models and fallbacks.** A harness's `avoid` list names model IDs
that no step is to run on, and a catalog entry's `fallback` lists the older
IDs that stand in for that entry's model, best first. `avoid` is the
repository's to set, and the template ships `avoid = []` for Claude. The
`fallback` chains are the template's: each Claude alias's chain names its
older models, and `fable` falls back to Opus because it has no older model
of its own. Codex and Copilot carry neither key.

Where a role's alias names a model its harness avoids, `resolve` prints the
first `fallback` entry the harness does not avoid as the model ID. It keeps
the alias and the effort, and appends `; avoided -> <ID>` to the source, as
in `profile guarded; avoided -> claude-opus-5`. This holds for every harness,
whichever source chose the alias: the profile, a flag, the session or the
local file. A role whose own model is not avoided resolves as before, even
where an older fallback entry is avoided, and `--selected` is unaffected.

**Where a model actually changes.** No skill changes the session's own
model for good: only the person's `/model` does, and no hook or tool can.

- *The adapter's turn model.* Each step that runs in the conversation names
  its role, and its generated adapter carries that role's `model:` and
  `effort:` from the default profile. Claude Code runs the turn that invokes
  the step on them and returns to the session's model afterwards. Being a
  committed file, an adapter cannot know a person's local file or the profile
  a run was given, so the step still resolves its model and says in one line
  when the run wants another.
- *Delegation.* The registry's `delegate` (`auto` by default; a local
  file's `delegate` wins) says whether the task loop's implementer, and
  verify and archive inside an unattended run, run in subagents started
  on their own models and efforts. The reviewer and the `drive` subagent
  are subagents either way, also given their efforts.
  `uv run python -m tools.agents.step_models delegate` prints the value
  and its source. Under `off`, or where a harness offers no subagent, the
  implement steps run in the conversation and the loop states their
  recommendation instead, and waves run serially.
- *What a run reads.* A run reads a skill it runs inside itself -- verify,
  archive, or propose inside ship -- rather than invoking it, so a step's
  adapter never moves the run's own orchestration onto its model.

An adapter names a model by its catalog alias, as Claude Code's `/model`
takes it. A session on a variant the alias does not name, such as a
longer context window, runs that step's turn without it.

Claude Code resolves an unpinned alias to the newest model the installed
version knows, so an alias is pinned whenever any of its IDs is avoided. The
pin is the project `env` variable for that alias:
`ANTHROPIC_DEFAULT_OPUS_MODEL`, `ANTHROPIC_DEFAULT_SONNET_MODEL` or
`ANTHROPIC_DEFAULT_HAIKU_MODEL`. Its value is the first ID, of the alias's model
followed by its `fallback` chain, that is not avoided: the substitute where its own
model is avoided, its own model where only an older entry is. `make agents`
writes it into `.claude/settings.json`.
The pin moves the session, when it runs on that alias, and every skill,
command and subagent alike, the Agent tool's alias included. The adapters
keep the alias, so none of them names a full ID. An alias without a variable,
`fable`, is not pinned: a step started on `fable` still runs Fable, and the
resolver's substitution only reports the model it would run instead. Codex and
Copilot get the resolver's substitution only, since neither reads such a
variable.

`openspec-apply` compares the change's profile with what will run in the
conversation before its first task and, at `supervised`, `task` and
`workpackage`, asks whether to switch first; unattended runs carry on and
report it. A recommendation is not otherwise a gate: a step never refuses
over one, and skips the line when the resolver fails.

**Overriding.** Highest first:

1. a flag the step was given this run, as its own skill translates it
   into the resolver's own: `--profile <name>`, or `--set <role>=<alias>`
   for one role, such as `--set explore=fable`;
2. what you said earlier in the session, such as "use opus for explore",
   which the step passes as `--session explore=opus`;
3. your own `.agents/models.local.toml`, which Git ignores;
4. the profile: `--profile`, else the local file's `profile`, else the
   registry's `default_profile`.

With the `openspec` module, the change's `profile:` line comes between the
flag and the local file, in item 4. Every step that acts on an existing
change -- the loop, update, verify, walkthrough and archive -- reads the
change's settings and passes it as `--change-profile`; explore and propose
have no change folder to read, since explore precedes one and propose
creates it. A change's `profile:` thus ranks above your local file: the file
states a general preference, the change states what its own work needs.

A local file sets a profile, or a model and an effort for a role:

```toml
profile = "economy"

[claude]
explore = { model = "opus", effort = "low" }
```

An effort belongs to the role, not the model: an override keeps the
role's effort unless the local file sets one. A step that runs in the
conversation gets the default profile's through its adapter.

Every subagent a run starts is given its role's effort with its model. A
local file may also set `delegate`, which the task loop reads.

Every value given is validated wherever it came from, including one a
higher source outranks, so a typo in a session override is reported
rather than silently beaten by a flag and left to surprise the next run.

**Checking and resolving by hand.** From the repository root:

```bash
make models-check
uv run python -m tools.agents.step_models resolve --harness claude \
    --roles explore --set explore=fable
```

`make models-check` holds the registry to its shape -- every harness a
complete catalog and
all seven profiles,
a `delegate`, where present, that is `auto` or `off` (an absent one reads as
`auto`), every profile every role with a model its catalog lists and a known
effort,
an opt-in model named by `frontier` only, and a default that is not
`frontier` -- and `make check` runs it.
The check is offline. It also holds every catalog
model to its harness's and vendor's ID form -- `claude-<family>-<n>[-<n>...]`
for Anthropic's models in Claude Code, `gpt-<n>[.<n>][-<name>]` for
OpenAI's in Codex, and in Copilot the display names
`Claude <Family> <n>[.<n>]` and `GPT-<n>[.<n>] <Name>` -- and reports two
aliases of one catalog that name the same model. Its findings for `avoid` and `fallback` cover a
malformed list, a malformed ID, an `avoid` entry that no catalog model or
fallback carries, and an alias whose model is avoided with no allowed model
left in its chain.
`resolve` prints one tab-separated line per role: role, alias, model ID
(the substitute where the alias's model is avoided), effort, and what decided
it; `--selected` keeps the session's own model
for every role and says so. `tools/agents/tests/test_step_models.py`
holds the committed registry complete and the precedence to the order
above.

## Parallel waves

A run of `openspec-apply` can execute several of a change's work packages
at the same time. What makes that safe is a declaration: a work package's
`Touches:` line in `tasks.md` names the paths its tasks touch, and
`make task-format-check` holds the tasks to it (see
[Task format](task-format.md)). Two work packages may share a wave only
where their footprints do not overlap, and one that declares none runs
alone.

How many run at once is the parallel limit. It resolves, highest first,
from `openspec-apply`'s `--parallel=<n>`, a limit the person stated
earlier in the session, the change's `parallel:` line, the workflow that
applies, and then 3 locally or 2 online; it is 1, the source naming the
reason, for a change on `strict` or `spec-driven`, and at the
`supervised` and `task` levels. The `per-task` cadence keeps its waves:
each task of a wave's work package runs in an implementer of its own,
and its staged changes are reviewed in that work package's worktree and
committed there with their fixes before the next task starts there.
`uv run python -m tools.planning.change_settings resolve <folder>` prints
it on its fourth line.

`tools/planning/waves.py` is the planner:

```bash
uv run python -m tools.planning.waves next openspec/changes/<name> --max=<n>
uv run python -m tools.planning.waves outside openspec/changes/<name> WP-NNN <path>...
uv run python -m tools.planning.waves held openspec/changes/<name>
uv run python -m tools.planning.waves deps openspec/changes/<name>
```

`next` prints the next wave, one work package per line: the first with
work left, no parking, and every dependency met -- a `WP-NNN` dependency
once that work package is finished and not parked, a task dependency,
`N.M`, once its tasks up to `N.M` are ticked, even where the package is
parked in a later task -- then each later such work package whose footprint is disjoint from those
already taken. `outside` prints the paths a sub-branch changed that its
work package's footprint does not cover -- the change's own `tasks.md`
always covered, its `review.md` and `decisions.md` never -- and exits 1
where it prints any. `held` lists each work package a parking keeps from
running, with the parked ones it reaches, for the stop report and the
walkthrough; `deps` lists each dependency with the paths the two
footprints share, for refine.

The loop runs each work package of a wave in a git worktree on a
`wave/<change>/WP-NNN` sub-branch, checks it with `outside`, reviews each
work package in its worktree before its merge -- per task under
`per-task`, once under `per-wp` -- and commits it there with its fixes,
merges the sub-branches back with `git merge --no-ff` in work-package
order with no review after a merge, and validates the wave once at its
boundary; under `batch` the branch is reviewed once after the run's last
task. A work package that reached beyond its footprint, or whose merge
conflicts, runs again serially afterwards. A sub-branch is never pushed, and its worktree
is removed as soon as it is merged. Starting the run is the consent for
those commits and merges, as `AGENTS.md` says.
The [task loop](../../.agents/skills/change-workflow/references/task-loop.md)
is the full procedure.

## Stacked pull requests

A change is planned to fit one pull request, and a long run can outgrow
that. The review budget is what notices: the reviewable lines a reviewer
would read, with lockfiles, test fixtures, the approved goldens under
`tests/golden/` and change folders left out.

```bash
uv run python -m tools.planning.stack budget openspec/changes/<name>
uv run python -m tools.planning.stack layers openspec/changes/<name> --head <branch>
```

`budget` prints the reviewable lines since the base, and beside them the state
those lines are in: `ok` below the warning threshold of 2,500, `warn` from
there, and `cut` from the cut threshold of 5,000. The state is what a caller
reads; the exit code is 0 for every measurement it could make and 2 for one it
could not.

The base is the merge base with `main` before the first cut, and after one the
later of the last cut and that merge base, so lines merged in from `main` count
nothing. `layers` prints the layers a submission would create, one per line,
and exits 2 on a `stack.md` it cannot submit from.

The loop measures the budget after each commit it makes and cuts only at a
validated boundary -- the end of a work package or of a wave, never a commit
inside one. Each cut is a line in the change's `stack.md`. No cut is made at
the boundary after which no unfinished work package remains, nor while a parked
work package has commits on the branch. Under `unattended` the run cuts and
records the cut as a decision; under every other level the cut is a stop that
asks the person.

Submitting the stack is the person's request. It creates one
`stack/<change>/L<n>` branch at each cut, the change branch being the top
layer, proves every layer on a commit with content, and registers the
layers as one native GitHub stack with `gh stack link`, which opens one pull
request per layer bottom-up: the lowest against `main`, each higher one
against the layer below. A lower layer's fix is carried upward by `gh stack
rebase` and pushed with `--force-with-lease`, to the stack's own branches
only. `gh stack` is the `github/gh-stack` extension of `gh` 2.90 or later; a
cloud session without it runs these commands on a machine that has it. The
change is archived on its top layer, once every lower layer has merged and a
second `openspec-verify` on that layer's `HEAD` has cleared it.
The `## Submitting a stack` section of
[`change-workflow`](../../.agents/skills/change-workflow/SKILL.md)
is the procedure.

## Verify rounds and the status report

`openspec-verify` is capped, and a session that starts new work can see what
an earlier one left. Both read git and the files on disk alone, through
`tools/planning/status.py`, beside the other `tools.planning` commands:

```bash
uv run python -m tools.planning.status rounds openspec/changes/<name>
uv run python -m tools.planning.status report
make openspec-status
```

`rounds` counts the `openspec-verify` sections in the change's `review.md`,
each headed `## <date> -- openspec-verify -- <commit> -- ...`, and prints
`passes <n>`, `last <commit>` (`-` with none) and the `mode` the next pass
runs in. The mode is `first` with no earlier pass, or where the last
verified commit is no longer an ancestor of `HEAD`, `delta` after one pass
and `final` after two or more. `openspec-verify` runs it before checking:
a `first` pass checks everything, a `delta` pass only what
`git diff --name-only <last commit>..HEAD` lists, the tasks and the decision
log, carrying forward each earlier finding whose file the diff does not list,
and the `final` pass, the cap, checks the same delta and records only the
CRITICAL findings still standing as `open` decisions of scope `verify` in
`decisions.md`, whatever the change's `decisions:` setting says, and carries
each WARNING forward as a WARNING, since a WARNING never blocks the archive.
Whatever its mode, a pass grades the affected documents on every pass,
running the document lister against the base a first pass uses (check 3).
On a stacked change the top layer is included (its first commit).
A finding an existing
`verify` entry already records carries forward as that entry, with no new
entry. The section names the new entries instead of the findings and its
next step is `openspec-walkthrough`, not another round of fixes. A
`full-unattended` run holds back its pull request at the cap: it commits
those entries as a record, pushes the branch and opens no pull request, as
for a CRITICAL.

`report`, which `make openspec-status` runs, prints one tab-separated line
for each change left open: where it was found, its name, its state and the
next step. It looks in the working tree, on each local branch but the checked-out one,
which the working tree covers, and on `origin/main` as last fetched, where an open change folder means a change
was merged without archiving.
A folder holding a `stack.md` is the exception: a stacked change leaves
one there until its top layer lands.
A change is `unfinished` where `tasks.md` is missing, holds no task, or has
an unticked task, `unverified` once every task is ticked and no verify section names
the tree's commit, and `unarchived` once one does. It prints
`No open changes.` where it finds none, never fetches or writes, and exits 0
whatever it finds, because it informs and gates nothing.
`openspec-propose` runs it before it writes a change and names what it lists
in one line, going on regardless.

## Workflows

A workflow is the repository's default for how a change runs, so a
change proposed without a setting of its own still runs the way the team
works. The template's workflows are the three speed tiers.
`.agents/workflow.toml` defines them and names the default one, and
`tools/planning/workflow.py` reads it:

```bash
make workflow-check
uv run python -m tools.planning.workflow list
uv run python -m tools.planning.workflow write <tier> openspec/changes/<name>
```

| Workflow | Schema | Loop | Autonomy | Testing | Profile |
| --- | --- | --- | --- | --- | --- |
| `fast` | `poc` | `per-wp` | `unattended` | `test-after` | `balanced` |
| `standard` | `lean` | `per-wp` | `unattended` | `tdd` | `balanced` |
| `strict` | `strict` | `per-task` | `supervised` | `tdd` | `best` |

The template defines the three speed tiers.
`standard` is on the `lean` schema, with its work packages and waves, and
reviews after every work package.
`strict` is on the `strict` schema and reviews after every task.
`fast`, the template's default, is on the `poc` schema, for a change that
changes no specified behavior, and reviews after every work package too:
one review over a larger change misses too much. A tier reaches only a
change on its own schema. `fast` reaches a `poc` change that names no
workflow, and `openspec-ship` and the `/plan:*` commands, which apply the
default tier, create their changes on it; `standard` and `strict` reach a
change on their schema the same way when one of them is the default, and
otherwise where a `--workflow` flag or the change's `workflow:` line names
it. In a
repository generated from the template, the scaffold's `update` brings a later
change of the template's default in as an uncommitted edit to review, and
a conflict where `init` or `/opsx:configure` chose another default.
The scaffold's `init --workflow standard` or `/opsx:configure` makes
`standard` the default instead: it then reaches `lean` changes. Under
`fast`, a `lean` change, which `openspec-propose` creates unless the request
or a tier says otherwise, keeps its schema's defaults unless it names a
workflow. The default workflow
never chooses a change's schema. A workflow may also set `refine`,
`parallel` and `grants`; a key it leaves out falls through to the schema's
default, shown as `-` in the table.
`grants` has no schema default, so a workflow that leaves it out grants nothing and leaves the question to
`openspec-refine`; `grants = []` is a value, which refine states and does
not ask about.

A tier may also set `profile`, a model profile `.agents/models.toml`
defines, and `decisions`, `open` or `defaulted`; no template tier sets the
second. A tier's `profile` reaches a change only through the `profile:`
line `workflow write` puts there: the resolver does not read it, so the
step-model precedence below is unchanged.

`workflow list` prints each tier on a line -- its name, schema, loop,
autonomy and profile, with `-` for a value it leaves out -- and `default`
after the default one. `workflow write <tier> <change folder>
[--decisions=<value>]` writes the tier's `workflow:` and `profile:` lines
into the change's `.openspec.yaml`, its `decisions:` line where the flag
or the tier sets one, and its `grants:` line where the tier lists some;
it replaces a line already there and leaves the others as they were. It
writes no `loop:` or `autonomy:` line, which the tier supplies through the
resolver, and it refuses, changing nothing, an unknown tier, a change on
another schema than the tier's and a `--decisions` value that is neither
`open` nor `defaulted`. The change keeps the lines it was given, so
editing the registry later changes nothing already written.
`openspec-propose` calls it.

`plan` and `poc` are aliases of `standard` and `fast`, accepted wherever a
workflow is named -- a `workflow:` line, `--workflow`, the registry's
`default` and `init --workflow` -- and resolved under the tier's name, so
a change written before the tiers keeps working. `spec` is refused, with a
message saying a `lean` change takes per-task review from a `loop:
per-task` line, because either tier it could map onto would silently
change that change's cadence or schema; `make workflow-check` and
`make task-format-check` report it. A table named `plan`, `poc` or `spec`
in the registry is reported too, since an alias cannot also be a tier.
On the scaffold's `update`, a repository that kept the template's `default`
and tables takes `standard` and the tiers as an uncommitted edit to review;
one whose `default` or a table differs from the template it was made from
-- an `init --workflow spec` or `poc`, a `/opsx:configure` answer, a hand
edit -- meets a conflict there, and the person picks a tier.

The default workflow applies to a change on its own schema only. For
such a change, each setting resolves highest first: a flag, a session
override, the change's own `.openspec.yaml` line, the workflow the run's
`--workflow` or the change's `workflow:` line names (below), else the
default one, the schema's default. `change_settings resolve` prints
`workflow <name>` as the source of a value it took from there. A change
on another schema keeps its schema's defaults, so a `strict` change is
still reviewed per task and run supervised. `workflow write` writes the tier's
`workflow:`, `profile:` and any `grants:` and `decisions:` lines into the
change, so those outrank the workflow.

Grants are the exception: no flag or session value sets them. A change's
grants come from its own `grants:` line, else the workflow that applies,
else none; the line replaces the workflow's list rather than adding to
it. `change_settings resolve` prints them as a `grants` line: the classes
joined by commas, `-` for an empty list or none, then the source,
`change`, `workflow <name>` or `none`.

A change's `decisions:` line says which status a run records a decision
it took on its own with: `open`, which a person reviews before the
archive, or `defaulted`, the run's own recommendation, which does not
block it. A decision under a granted stop and a `run.scope-overflow`
narrowing stay `open` whatever the line says. Like the grants, it has no flag or session value, and no
workflow or schema sets it either: the line is the change's own, and a
change without one records `open`. `change_settings resolve` prints it
as a `decisions` line before the workflow's, the status then the source,
`change`, or `open` and `default` where the change names none.
`make task-format-check` reports any other value at its line.

A change may name its workflow on a `workflow:` line in its
`.openspec.yaml`, and `openspec-apply`, the refine gate and
`openspec-refine` take `--workflow=<name>`; the other steps read only
the change's profile from the resolver, which no workflow sets.
`openspec-apply` writes the line when a run names a workflow the change
does not, so a resumed run keeps it. The workflow that applies is the flag's, else the
change's line, else the default; one that is named must exist and be on
the change's schema, which `make task-format-check` and the resolver
both report. The resolver prints the workflow and its source on its own
line, `workflow - none` when none applies.

The registry also names commands, in a top-level `[commands.<group>]`
table mapping a command to the skill it runs; a `commands` table inside a
workflow is reported. `make agents` writes each as
`.claude/commands/<group>/<command>.md` and
`.github/prompts/<group>-<command>.prompt.md`: a pointer to the skill,
like the `/opsx:*` adapters, that names the group and says it passes no
`--workflow`, so every command runs the repository's default tier: a
repository whose default is `strict` runs `/plan:implement` under
`strict`, and one whose default is `fast` under `fast`. A command names no
tier of its own.
The generator knows its own files by that sentence: `make agents-check`
compares them, a command removed from the registry has its files
removed, and a hand-written command in the same folder is never
touched. `opsx` is reserved for the skills' own adapters.

| Command | Skill |
| --- | --- |
| `/plan:proposal` | `write-proposal` |
| `/plan:plan` | `openspec-propose` |
| `/plan:refine` | `openspec-refine` |
| `/plan:implement` | `openspec-apply` |
| `/plan:review` | `openspec-verify` |
| `/plan:archive` | `openspec-archive` |

In Copilot the same commands are `/plan-proposal` and so on.
Because a wave reviews each task inside it as well, per-task and
per-work-package review differ only in how often they review.

The model profile and `delegate` stay in `.agents/models.toml`, whose
`default_profile` is the repository's; a person's own
`.agents/models.local.toml` outranks both. The scaffold's `init --workflow
<name> --profile <name>` sets the two defaults when the repository is
created, and `openspec-configure`
(`/opsx:configure`) interviews a person, one question at a time, and
writes the answers: the repository's defaults into the tracked
registries (`.agents/workflow.toml`, `.agents/models.toml` and
`.agents/preferences.toml`), a personal override only into a gitignored
local file (`.agents/models.local.toml` or `.agents/preferences.local.toml`).
`make workflow-check`, in the gate, reports a missing `fast`, `standard` or
`strict`, a default that names no workflow, a `profile` that
`.agents/models.toml` does not define, an unknown key, a value the schema
folders or the change settings do not accept, a command naming no skill,
a command or a command group whose name is not lowercase words joined by
hyphens, a `commands` table inside a workflow, two commands that would make one prompt, and a
`full-unattended` autonomy: starting such a run is the request to open
its pull request, so a person asks for it per change or per run, never
through a default.
`tools/planning/tests/test_workflow.py` holds both tables above to the
registry row by row.

## Preferences

A preference is a choice the repository makes about how its steps talk
to a person and how they act on recurring questions. `.agents/preferences.toml` holds them, one table per group
of keys, and `tools/planning/preferences.py` reads it. A person may set
the same keys in `.agents/preferences.local.toml`, which is gitignored
and never committed:

```bash
uv run python -m tools.planning.preferences resolve suggest.mode
uv run python -m tools.planning.preferences resolve suggest.mode \
    --session=off
uv run python -m tools.planning.preferences list
uv run python -m tools.planning.preferences record archive.commit
uv run python -m tools.planning.preferences remember archive.commit commit
make preferences-check
```

A key resolves to the first source that sets it, highest first: a value
given with `--session`, the personal file, the tracked file, then the
key's default. `resolve` prints the value and then its source, tab
separated. The source is `session`, `local` (the personal file),
`tracked` or `default`: `aggressive` and `tracked` say the tracked file
set it. A missing file reads as empty. Every value given is validated, including
one a higher source outranks, so a bad value in a file is reported
rather than hidden by a session value.

The keys:

| Key | Values | Default | Declared in |
| --- | --- | --- | --- |
| `suggest.mode` | `aggressive`, `normal`, `off` | `aggressive` | [`next-step.md`](../../.agents/skills/change-workflow/references/next-step.md) |
| `archive.spec-links` | `ask`, `add`, `skip` | `ask` | [`openspec-archive`](../../.agents/skills/openspec-archive/SKILL.md) |
| `archive.commit` | `ask`, `commit` | `ask` | [`openspec-archive`](../../.agents/skills/openspec-archive/SKILL.md) |
| `walkthrough.commit` | `ask`, `commit` | `ask` | [`openspec-walkthrough`](../../.agents/skills/openspec-walkthrough/SKILL.md) |
| `propose.commit` | `ask`, `commit` | `ask` | [`openspec-propose`](../../.agents/skills/openspec-propose/SKILL.md) |
| `run.scope-overflow` | `ask`, `narrow-and-backlog` | `ask` | [`task-loop.md`](../../.agents/skills/change-workflow/references/task-loop.md) |

`suggest.mode` sets the next-step line that each OpenSpec step ends with: one
line naming the command that comes next, which the person runs. Under
`aggressive`, the default, the line names the command that goes furthest
without a stop the change's settings would hit; under `normal` it names the
next step in order; under `off` the step prints no line. A step never acts on
the line. The rule and each step's command in both modes are in
[the next-step reference](../../.agents/skills/change-workflow/references/next-step.md).

The other five keys are standing answers: each stands in for a question a
step asks, and `ask`, the default, keeps the question. `archive.spec-links`
replaces the offer to link the spec after an archive; `archive.commit`,
`walkthrough.commit` and `propose.commit` each replace the offer to commit
that skill's own result locally; `run.scope-overflow` replaces the stop a
run at `unattended` or above makes when work exceeds the change's promise.
That answer settles only the part of the scope stop about work beyond the
promise, from `unattended` up; every other hard stop stays as it was. Under
`narrow-and-backlog` the run narrows the promise, adds an item to
`docs/internal/backlog.md` and records an `open` decision, which the
walkthrough reviews before the archive, instead of stopping; a change whose
grants name `scope` is decided by the grant, and the key is not read. The committed `.agents/preferences.toml` sets every standing answer to
`ask`, so a repository generated from the template starts with each of
them at `ask`.

`remember <key> <value>` writes one answer to
`.agents/preferences.local.toml`, creating the file when it is missing and
keeping its other lines, and prints one line naming the key, the value and
the file. An unknown key, or a value the key does not accept, exits 2 and
writes nothing, as does a file that is not valid TOML or one whose text the
edit cannot extend without changing other keys.

`list` prints every key with its value and its source, one key per line,
tab separated. `record <key>` resolves the key as `resolve` does and prints
the one line a step shows when it acts on a standing answer without asking,
naming the key, the value and where it came from: ``standing answer
`archive.commit` = `commit` (`.agents/preferences.local.toml`)``. The origin
is the file that set the value, `stated this session` for `--session`, or
`the default`. A key that resolves to `ask` prints nothing and exits 0, so
empty output reads as "ask"; `resolve` says why. Both exit 2 as `resolve`
does, on an unknown key, a value the key does not accept or a file that is
not valid TOML.

`make preferences-check`, in the gate, reads both files and reports one
line per problem, naming the file and the key: a key or table the code
does not declare, or a value a declared key does not accept. It also
holds the registry itself to a fixed list of terms, and reports a
declared key or accepted value that names a push, a pull request, a
merge, a credential, a never-commit path, a gate or a prerequisite, saying
that no standing answer covers it. The first three are never answered in
advance, and the rest are the hard stops no grant covers. A term matches
whatever separates its words, and anywhere in a word except `gate`, which
matches only at the start of one, so `pull-request`, `pushed` and
`automerge` are reported and `delegate` is not. It exits 1
on a finding, 2 on a file that is not valid TOML and 0 otherwise. The
keys it knows are those `tools/planning/preferences.py` declares, so a
new key is added there first. The file belongs to the `openspec` module,
so a repository generated without that module does not carry it.

### What a `commit` answer covers

A `commit` answer to `archive.commit`, `walkthrough.commit` or
`propose.commit` is the second of three named exceptions to the local
commit rule in `AGENTS.md`, beside the implement loop's and a
`full-unattended` run started by name. It covers the declaring skill's own
result only, by named paths, on the current branch:

- `archive.commit`: the archived change folder, the spec deltas merged into
  `openspec/specs/` and any spec link the archive added.
- `walkthrough.commit`: the walkthrough's own edits in the change folder.
- `propose.commit`: the change folder `openspec-propose` wrote and the removal
  of the planning proposal it moved in, which is also `openspec-ship`'s local
  commit of the proposed change at a level other than `full-unattended`,
  whose start covers that commit itself.

It never covers a push, a pull request, a merge, an amend, a rebase or any
other file, and it never applies on `main`. A "don't commit" in the session
resolves every `commit` key to `ask`. `AGENTS.md`
states this exception among [the rules](../../AGENTS.md#commits-pushes-and-pull-requests).

### The remember offer

When a step asked a standing-answer question because its key resolved to `ask`,
and the person's answer maps to a value other than `ask`, the step offers
"remember this for the repository?" once, at the end of the step. A yes runs
`remember` and writes the person's own file, which no one else sees. A no, or
no reply, writes nothing, and the step asks again next time. An answer that
maps to no value, or to `ask`, gets no offer, and a step never offers where a
standing answer already supplied the value. The rule, with where in a step the
offer comes, is in the
[standing answers reference](../../.agents/skills/change-workflow/references/standing-answers.md#the-remember-offer).

### From personal to the repository

An answer written by `remember` is personal. It becomes the repository's only
when the person moves it into the tracked `.agents/preferences.toml`: by
saying so to the step, by editing the file, or by answering for the repository
in `/opsx:configure`. A step that makes that edit changes the key's line and
nothing else, and leaves it uncommitted: no standing answer covers it, and the
person decides what becomes a commit. The edit leaves the tree dirty, so
`openspec-apply` refuses to start until the person commits or reverts it.

### The configure section

`openspec-configure` (`/opsx:configure`) reviews every key `preferences list`
prints, one at a time, with its value, its source and the values it accepts.
For a standing answer it recommends `ask` wherever nothing in the
repository's history or the session shows otherwise; for `suggest.mode` it
recommends keeping the value it has. The repository's answer edits that key's
line in `.agents/preferences.toml`; the person's own goes through `remember`
into `.agents/preferences.local.toml`. It offers only the keys
`preferences list` prints and the values the table above accepts, and
checks the result with `make preferences-check` along with the registry
checks.

## Full-unattended runs and shipping

`full-unattended` is the fifth autonomy level. A run at that level runs
the task loop exactly as `unattended` does and then carries the change
on: it archives it where no decision is open -- a `defaulted` entry does
not block it -- pushes the session's branch, opens a ready-for-review
pull request against `main` or submits the change's stack, and drives
that pull request's CI to green with a subagent on the `drive` role's
model. The pull request body lists each `defaulted` decision and says
that merging accepts them. It never merges and never enables
auto-merge. Starting the run is the request for those pushes and that
pull request, and nothing more.
[A full-unattended run after verify](../../.agents/skills/change-workflow/references/full-unattended.md)
is the procedure.

Online the level runs from any source. Locally it runs only from the
flag `--autonomy=full-unattended` that the run's start passes:
`openspec-ship` passes it on its hand-off, and a person's words in the
turn that starts `openspec-apply` are turned into it. From a change's
`autonomy:` line, a tier or a statement in the session, the settings
resolver turns it into `unattended` for a local run, the source followed
by `-- named in the run's start for a local run`, so a tier or a line
alone never pushes a local branch. Started by name, a local run is the
third named exception to the local commit rule in `AGENTS.md`. Before its
first task it states that it will push and open a pull request, naming
the branch, and checks that `gh auth status` exits 0 and
`git remote get-url origin` names a remote; where either fails, it
commits the archive and stops at the committed, archived branch,
reporting the push and the pull request as owed. An earlier "don't push"
or "don't commit" in the session still holds, and the cover lapses once
the branch's pull request has been merged or closed.

`openspec-ship` is the one skill that goes from a feature request to that
pull request. It proposes the change with a speed tier (`--workflow=<tier>`, the
registry's default tier without it; `--preset` is refused, naming
`--workflow`) and records each question it would have asked as a decision where the
change runs unattended: `open`, or `defaulted` where the change's
`decisions:` setting is `defaulted`. Where the tier's level is
`unattended`, which covers `fast` and `standard`, it commits the change and hands it to
`openspec-apply` with `--autonomy=full-unattended`, locally as well as
online, naming the branch the run will push before the hand-off:
starting it is the request for that run's commits, its push and its
pull request. At another level, which covers `strict`, online it commits the change and runs
`openspec-apply` on it; locally it offers the commit and stops, since
starting it is no consent for that run's commits. Under `propose.commit`
`commit` ([Preferences](#preferences)) it makes that local commit of the
proposed change itself and still stops, with no push, pull request or
apply run. It is reachable as
`/opsx:ship`, `/opsx-ship` or `$openspec-ship`.

`--autopilot`, given to `openspec-ship` (`/opsx:ship --autopilot`, `/opsx-ship --autopilot`
or `$openspec-ship --autopilot`), stands for `--workflow=standard --decisions=defaulted`, as if
the person had started ship by name with those flags, so the run is `full-unattended` locally as
well as online, with the same consent and the same stops. A `--workflow` other than `standard`,
or a `--decisions` other than `defaulted`, beside it is refused with nothing written, naming both
flags. The `--decisions=defaulted`
flag writes a `decisions: defaulted` line, which makes the run record its own decisions as
`defaulted`, all but a decision under a granted stop and a
`run.scope-overflow` narrowing, which stay `open`.
The pull request body lists each `defaulted` decision, merging it accepts them, and `openspec-walkthrough` can review them on the branch first.
Without `--decisions`, a change ship proposes records its
decisions as `open`, since no tier sets a `decisions:` line.

## Deferred checks in online sessions

An online session may lack what a check needs: a Docker daemon, or a
program `make setup` cannot install there. Rather than stop at such a
check, the task loop asks first:

```bash
tools/dev/check-available.sh 'make <target>'   # 0: can run here; 77: cannot, and why
```

It runs nothing. A command is unavailable when its program is not
installed, or when it is a `make` target that
`tools/dev/check-requirements.txt` gives a requirement this session lacks;
add a line there when a new target needs a program or a Docker daemon
beyond what `make setup` installs. In a repository whose `.github/ci.toml`
sets `runner = "commands"`, a mapped command is asked about with the target
it stands for, and the target's requirements decide, since the mapped line
runs under bash and its first word need not be a program:

```bash
tools/dev/check-available.sh --target test-cpp '<the command test-cpp maps to>'
```

A `Validate:` command the check reports unavailable is deferred: the task
is implemented anyway, and its `Outcome:` records
`Deferred: <command> -- <reason>` in the shape
[Task format](task-format.md) defines. A check that can run and fails is
never deferred. The next run that can run the command discharges it before
its first new task, `openspec-verify` reports each one still open as a
WARNING, and a `full-unattended` pull request lists each one with the CI job
that runs it.
The [procedure](../../.agents/skills/change-workflow/references/task-loop.md#in-an-online-session)
is in the task loop.

## `ARCHITECTURE.md`

A component may keep an agent-facing map of its internals,
`ARCHITECTURE.md`, beside its short `README.md` where it has one. Its
sections are fixed: Purpose, Structure,
Data flow, Public surface, Invariants, Extension points, Dependencies and
Related specs and ADRs, in that order, a section that does not apply
saying `None.`. `make architecture-check`, inside `make test`, prints
`<file>:<line>: <message>` for a missing first-level title and for a
section missing or out of order, and exits 1 on any finding. Write one
when a component's internals stop fitting in its `README.md`, not before.

## The listing budget

A harness shows every skill's `description` to the model. The listing is
therefore a **budget**, not a free index: each auto-invocable skill spends
attention on every request, whether or not it is relevant.

So `disable-model-invocation: true` is applied broadly — not because a skill is
dangerous, but to reserve the budget for the ones that should fire on their own.
It is also one more reason the scaffold removes the skills of a module a
repository did not select, rather than leaving them dormant.

## Skill inventory

**OpenSpec family** (`metadata: family: openspec`) — the default for anything
planned:

| Skill | Purpose | Invocation |
| --- | --- | --- |
| `openspec-explore` | Thinking partner for one idea before it becomes a change; reads code and specs, compares options. Never creates a change. | auto |
| `openspec-propose` | Turn a request or a reviewed planning proposal into a strictly valid change on the schema it needs (`lean`, `poc` or `strict`), moving the proposal in as `planning.md`; splits oversized work into ordered changes. Never implements. | user only |
| `openspec-refine` | Review a change's architecture and its readiness for an unattended run -- dry red steps, unavailable checks, unplanned toolchain or fixture changes, open questions, grants, spikes -- and record a verdict in `refine.md` that `openspec-apply`'s gate reads. | user only |
| `openspec-grill` | Interview the person about a planning proposal or a change, one question at a time with a recommended answer, until no branch is left open; records each answer. | user only |
| `openspec-configure` | Interview the person about the repository's defaults -- the workflow, each workflow's settings, the model profile, `delegate`, each preference key and their own overrides -- and write them to `.agents/workflow.toml`, `.agents/models.toml`, `.agents/preferences.toml` and the gitignored `.agents/models.local.toml` and `.agents/preferences.local.toml`. | user only |
| `openspec-update` | Revise an existing change when a requirement moved, without losing finished work. | auto |
| `openspec-apply` | Run `tasks.md` task by task, reviewed by a fresh context at the change's own cadence, then committed once with its fixes and records -- a task under `per-task`, a work package otherwise. | user only |
| `openspec-verify` | Check of tasks, requirement-to-test coverage, design or decisions, and branch; writes its section at the top of `review.md`. It counts its own passes with `tools.planning.status rounds`: the first checks everything, the second checks only what changed since the last pass and grades the affected documents on every pass, and the third is the cap, which records only the CRITICAL findings still standing as `open` decisions in `decisions.md`, scope `verify`, carries each WARNING forward as a WARNING, and names `openspec-walkthrough` as the next step. | auto |
| `openspec-archive` | Merge spec deltas into `openspec/specs/` and retire the change folder, only after verify cleared, and only while no decision is open or parked. | user only |
| `openspec-walkthrough` | Review a change's open decisions and parked work packages with the person, and offer its `defaulted` ones, one at a time, recording each answer, then resume the run once nothing is open or parked and work is left. | user only |
| `openspec-ship` | Take one feature request to a ready-for-review pull request: proposes it through a speed tier and hands it to `openspec-apply` online, and locally where the tier's level is `unattended`. Never merges. With `--autopilot`, it runs the standard tier with decisions defaulted, `full-unattended` locally as well as online. | user only |

A change is written on one of three project schemas in `openspec/schemas/`,
which `openspec-propose` picks: `lean`, the default — a proposal with a
Decisions section, spec deltas, and a `tasks.md` whose groups are the work
packages; `poc` for a proof of concept that changes no specified behavior; and
`strict` — a design and one file per work package — for behavior under
characterization, a re-baseline of a recorded contract or golden fixture, a
migration step, or a component-boundary move.
[Task format](task-format.md) defines each form, and `make task-format-check`
enforces it. The workflow that applies, else the schema, sets how the
change runs: its review cadence (`loop:`) and its autonomy level
(`autonomy:`), which a change may name for itself and `openspec-apply`
resolves and states before its first task --
`uv run python -m tools.planning.change_settings resolve <folder>` prints
them, with the profile, the parallel limit, the testing mode, the refine setting, the grants, the decisions setting and
the workflow, each with its source. A run at `unattended` records every
judgment it makes for itself in the change's `decisions.md`, which
`uv run python -m tools.planning.decisions check <folder>` holds to its
format; `openspec-walkthrough` reviews those entries with a person and
`openspec-archive` refuses while one is open or parked. Under a
`decisions:` setting of `defaulted` the run records its own decisions as
`defaulted` instead -- all but a decision under a granted stop and a
`run.scope-overflow` narrowing, which stay `open` whatever the setting --
which does not block the archive: `openspec-verify`
reports each as a SUGGESTION, and merging without a review accepts them.
The walkthrough offers them for review on the pull request's branch.
Where the walkthrough records `changed` for a decision of a change the
run already archived, it first reverts the archive commit with
`git revert`, restoring the open change folder, and the fix takes the
ordinary path through `openspec-update` and `openspec-apply` to a second
archive. A parked work
package holds only the work packages an unmet dependency ties to it, and
the run carries on with the rest to the end of the change. Once the
walkthrough leaves nothing open or parked and a task is still unticked,
it resumes the run itself -- online without asking, locally on the
person's yes to resuming, asked together with its commit offer, or, under
`walkthrough.commit` `commit` ([Preferences](#preferences)), after
committing its own edits, on the person's yes to the resume question
alone -- so a reopened parking runs without a second start.

Before an unattended run, `openspec-refine` settles what would otherwise
stop it -- it runs the tests that already exist against their tasks'
stated reasons, checks every `Validate:` command, plans toolchain and
fixture changes as tasks, asks every open question in one round, asks
about each dependency whose work packages share no path, asks which hard
stops the person grants where the change's grants resolve from none, and adds a `WP-000` spike for an
unknown -- and ends `refine.md` with a verdict. Three more lines a
change may name for itself: `refine:`, whether
`openspec-apply` refuses (`required`, the default on `strict`), warns
(`recommended`, on `lean`) or ignores (`off`, on `poc`) a missing or
insufficient verdict, through `uv run python -m tools.planning.refine
gate <folder>`; `testing:`, `tdd` or `test-after` (the default on `poc`),
where the test comes after the change and the reviewer checks that it
discriminates; and `grants:`, the classes of hard stop the person
accepted in advance, which a run handles as a `decide` finding at its
level. `openspec-grill` is the optional, deeper interview for a plan
that is still soft.
[Task format](task-format.md#the-refine-record) states the record and the gate.

The OpenSpec CLI itself is pinned in `tools/openspec/package.json` and
locked in its `package-lock.json`; `make setup-openspec` installs it and
`make openspec ARGS='<command>'` runs it, with its telemetry and update
check switched off. `make openspec-validate`, in the gate, validates every
spec and open change strictly.

A decision that still constrains work after its change merges is
an architecture decision record in [`docs/adr/`](../adr/README.md), and
`make adr-check` holds every record to its index and its sections, rejects a
duplicate number and a title that does not read `# ADR NNNN:` with its file's
own number, and holds each repository's records to its range: the template's
below 0100, a generated repository's own from 0100. It also holds a record's
`Status:` to its index row's, so an "extended by" recorded in one place only
fails.

**Planning:**

| Skill | Purpose |
| --- | --- |
| `write-proposal` | Write an idea or an exploration up as a planning proposal, `docs/planning/<slug>.md`, from the template in its `references/`: problem, evidence, options, recommendation, scope, risks, open questions, next step. Plans no task. |

A planning proposal is for a person to review and refine before any work
is planned, so a plain "create a proposal" reaches this skill, which every
repository has, and task planning starts only when someone asks for it.
`openspec-propose` is user-invoked for that reason, and given a proposal
it takes it as its input and moves it into the change as `planning.md`,
where it is archived with the change.
The file is tracked on the branch that will execute it, so a reviewer and
an online session see it, and never reaches `main`: `make proposals-check`,
in `make test` and in every CI run's test step, fails while any file is
left under `docs/planning/`. A draft
pull request runs lint only, so it can carry a proposal for review.

**Build, test and quality:**

| Skill | Purpose |
| --- | --- |
| `building` | What "build it" means here, and the commands that stand in for a build step where a stack has none. |
| `execute-tests` | Choosing among `make test`, one stack's suite, a narrowed single-test run and `make check`; rerunning a failure. |
| `formatting` | `make format` / `format-check`, and the paths a formatter must never touch. |
| `troubleshooting` | The failure catalog: stale adapters, lockfile drift, the type checker at a module boundary, a linter that checked nothing, a rewritten fixture, a full disk. |
| `systematic-debugging` | Root-cause methodology; triggers on "three fixes failed" or thrashing. |
| `verification-before-completion` | The gate before claiming completion; triggers on "done", "all tests pass". |

**Python** (`metadata: module: python`):

| Skill | Purpose |
| --- | --- |
| `python-governance` | Banned APIs, import rules, logging, subprocess, type hints, strict parsing. Auto-surfaces on `**/*.py`. |
| `python-design` | Design patterns, module organization, code smells. Auto-surfaces on `**/*.py`. |


**C++** (`metadata: module: cpp`):

| Skill | Purpose |
| --- | --- |
| `bazel-patterns` | The `project_cc_*` macros, the module file and its lock, the local registry, feature flags and the `.bazelrc` configurations. |
| `cpp-design` | Package layout under the C++ roots, interfaces, ownership and error handling, tests and benchmarks. Auto-surfaces on C++ sources. |
| `cpp-governance` | The rules the compiler warnings, clang-format and clang-tidy enforce, and when a suppression is acceptable. Auto-surfaces on C++ sources. |
| `sanitizers` | Running and reading AddressSanitizer, UndefinedBehaviorSanitizer and ThreadSanitizer findings. |




**Review and audit:**

| Skill | Purpose |
| --- | --- |
| `change-workflow` | The spine: the loop for an ordinary change. |
| `code-review` | Structured review of a branch or change; writes `review.md` and changes no other file. |
| `code-auditor` | Whole-repository health assessment, read-only, severity-ranked, with file:line evidence. Defers security to `security-audit`. |
| `security-audit` | Deep pass over the repository's real attack surfaces: untrusted input and parsers, authentication, secrets, dependencies, and the CI workflows. |

`change-workflow`'s `references/task-loop.md` and `references/task-review.md`
are the *single* definition of the per-task loop, linked by `openspec-apply`
rather than duplicated.

## Reviewing skill text

A skill file is an instruction to an agent. Read its full text before it lands
here, and check specifically for instructions that would commit or push without
being asked, fetch and execute remote content, install an unpinned tool or
dependency, or otherwise weaken this repository's stated rules.

That review matters most for text copied from elsewhere, which is how most
skills arrive.
