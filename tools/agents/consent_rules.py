"""The commit, push and pull-request rules are stated once, in AGENTS.md.

`AGENTS.md` states every rule for when an agent may commit, push, or open or
merge a pull request in one section, `## Commits, pushes and pull requests`.
This check holds the instruction layer to that:

- every statement in `STATEMENTS` of a selected module appears in that
  section: each of its phrases, with whitespace flattened, marker lines
  dropped and blockquote markers stripped. Where `AGENTS.md` still carries
  the `openspec` module's markers, as the template does, an `openspec`
  statement appears inside one of that module's blocks;
- no statement appears anywhere else in `AGENTS.md`, in `CLAUDE.md` or in any
  Markdown file under `.agents/skills/`. A file copies a statement when it
  carries one of its phrases of `SIGNATURE_LENGTH` characters or more, a
  sentence or a clause of one, or else every one of its phrases, so a
  procedure that names a wave's branch pattern or a stack's is not a copy;
- every file in `LINK_FILES` of a selected module refers to the section: by
  a Markdown link whose path, read from the file's own directory, is
  `AGENTS.md` at the repository's root, with the anchor
  `#commits-pushes-and-pull-requests`. A file
  `tools/agents/tests/skills_contract_test.sh` keeps from linking outside the
  skills root -- a file under a skill's `references/`, and a `SKILL.md` whose
  skill directory holds other files -- names a repository document rather
  than linking it, so it may refer by the backticked path
  `AGENTS.md#commits-pushes-and-pull-requests` instead. So may
  change-workflow's `SKILL.md` where a selection without OpenSpec removed its
  references, since its text is the template's, written beside them; every
  other file, `CLAUDE.md` and a single-file skill among them, links.

A statement is tagged with the modules whose blocks carry it: `core`, in every
repository, `openspec`, or `advanced-runs`, a statement of several modules
holding only where all of them are selected. A name with a leading `!`, as
`!advanced-runs`, holds only where its module is left out, which is how the
variant of a sentence without the module states what a repository without it
does. A link file is tagged with one module. The selection is
`.agents/selection.toml`'s `modules` list; the template, which has no answers
file, selects every module and so holds every variant. The check is textual: it
finds a deleted statement, a copied one and a missing link, not a paraphrase.

ADRs, specs and the guides under `docs/development/` are not instruction
files and are not read.

    uv run python -m tools.agents.consent_rules [--root <repository>]

It prints each finding as `<path>: <message>` and exits 1 on any.
"""

from __future__ import annotations

import argparse
import re
import sys
import tomllib
from collections.abc import Collection, Sequence
from dataclasses import dataclass
from pathlib import Path

AGENTS = "AGENTS.md"
CLAUDE = "CLAUDE.md"
SKILLS = ".agents/skills"
ANSWERS = ".agents/selection.toml"
HEADING = "## Commits, pushes and pull requests"
ANCHOR = "commits-pushes-and-pull-requests"
# The section as a backticked path: the reference of a file that may not link
# outside the skills root.
NAMED = f"`{AGENTS}#{ANCHOR}`"
# The skills the template ships with reference files that a selection may
# remove: change-workflow's references are the openspec module's, so a
# repository rendered without it leaves the SKILL.md a single file whose text
# is still the template's, written where it may not link out.
NAMED_ALWAYS: frozenset[str] = frozenset({"change-workflow"})
CORE = "core"
OPENSPEC = "openspec"
ADVANCED_RUNS = "advanced-runs"

_MARKER_RE = re.compile(r"^\s*(?:#|//|<!--)\s*module:(?:begin|end)\b.*$")
_BLOCK_RE = re.compile(
    r"^\s*(?:#|//|<!--)\s*module:(?P<verb>begin|end)\s+(?P<neg>!?)"
    r"(?P<module>[a-z][a-z0-9-]*)"
)
_QUOTE_RE = re.compile(r"^\s*>\s?")
_SECOND_LEVEL_RE = re.compile(r"^## (?!#)")
_LINK_RE = re.compile(r"\]\(\s*(?:<([^<>]+)>|([^()\s<>]+))")
# A phrase this long is a sentence or a clause of one, and copying it alone is
# a copy of its statement; a shorter one, such as a branch pattern, a command
# or a term, counts only beside every other phrase of its statement.
SIGNATURE_LENGTH = 40


@dataclass(frozen=True)
class Statement:
    """One rule the section states, found by its phrases."""

    id: str
    modules: tuple[str, ...]
    phrases: tuple[str, ...]


@dataclass(frozen=True)
class Finding:
    path: str
    message: str

    def __str__(self) -> str:
        return f"{self.path}: {self.message}"


# The sentences that state the standing-answer exception and a full-unattended
# run's consent, which AGENTS.md states word for word, and this check holds it
# to them.
_STANDING_EXCEPTION = (
    "A `commit` answer to `archive.commit`, `walkthrough.commit` or "
    "`propose.commit` is a second named exception to the local commit rule, "
    "beside the implement loop's: it covers the declaring skill's own result "
    "only, by named paths, on the current branch -- never a push, a pull "
    "request, a merge, an amend, a rebase or another file -- and it never "
    "applies on `main`."
)
_FULL_UNATTENDED_CONSENT = (
    "Starting a `full-unattended` run by name -- `openspec-ship`, or "
    "`openspec-apply` with `--autonomy=full-unattended` -- or, online, from any "
    "source, is the request to push the session's branch, which the run names "
    "before it starts, to open that change's pull request -- ready for review "
    "unless the person asked for a draft -- or to submit its stack, and to push "
    "the commits that get its CI green, locally and online alike; a level that "
    "reaches a local run only through an `autonomy:` line, a workflow or an "
    "earlier statement in the session is not that request, and nothing covers "
    "merging a pull request, enabling auto-merge, a force push or a push to any "
    "branch but that one and its stack's layers."
)
# The same sentence where the advanced-runs module is left out: no stack, so
# the request covers the push, the pull request and the CI fixes alone.
_FULL_UNATTENDED_CONSENT_NO_STACK = (
    "Starting a `full-unattended` run by name -- `openspec-ship`, or "
    "`openspec-apply` with `--autonomy=full-unattended` -- or, online, from any "
    "source, is the request to push the session's branch, which the run names "
    "before it starts, to open that change's pull request -- ready for review "
    "unless the person asked for a draft -- and to push the commits that get its "
    "CI green, locally and online alike; a level that reaches a local run only "
    "through an `autonomy:` line, a workflow or an earlier statement in the "
    "session is not that request, and nothing covers merging a pull request, "
    "enabling auto-merge, a force push or a push to any branch but that one."
)

STATEMENTS: tuple[Statement, ...] = (
    Statement(
        "local-same-turn",
        (CORE,),
        (
            "never run `git commit` or `git push` unless the user asks for it "
            "in that same turn",
        ),
    ),
    Statement(
        "local-means",
        (CORE,),
        (
            '"Locally" means the user\'s own machine or development container',
            "any session that cannot tell where it runs",
        ),
    ),
    Statement(
        "local-own-request",
        (CORE,),
        ("every commit and every push needs its own request",),
    ),
    Statement(
        "local-not-a-request",
        (CORE,),
        (
            "the user approved a commit, or twenty, earlier in the session",
            "every previous step of this task ended in a commit and a push",
            "the change is finished, validated and obviously correct",
            "a task was described that cannot be *verified* without pushing",
        ),
    ),
    Statement(
        "local-change-files-and-stop",
        (CORE,),
        (
            "are requests to change files",
            "Change the files, say what is ready, and stop.",
            "The user decides what becomes a commit, and when.",
        ),
    ),
    Statement(
        "local-rhythm-not-consent",
        (CORE,),
        ("The rhythm is not consent.",),
    ),
    Statement(
        "pr-merge-own-request",
        (CORE,),
        (
            "A pull request and a merge each need their own request",
            "it does not cover opening a pull request or merging one; each "
            "still needs its own request",
        ),
    ),
    Statement(
        "ci-run-own-request",
        (CORE,),
        (
            "A manual workflow run and the `ci:full` label each need their own "
            "request too, online as well as locally",
            "an agent never dispatches a run or adds the label on its own",
            "no exception below covers either, because each spends CI minutes "
            "nobody asked for",
        ),
    ),
    Statement(
        "online-default",
        (CORE,),
        (
            "Online sessions commit and push by default.",
            "a cloud sandbox such as Claude Code on the web",
            "pushes to the branch that session was created for, without asking",
        ),
    ),
    Statement(
        "online-switch-off",
        (CORE,),
        (
            'an explicit "don\'t commit" or "don\'t push" holds for the rest of '
            "the session until they lift it",
            'after "don\'t push", commits go on',
        ),
    ),
    Statement(
        "online-one-branch",
        (CORE,),
        (
            "it covers commits, and pushes to that one branch",
            "never to any other branch, and never a force push",
        ),
    ),
    Statement(
        "online-lapses",
        (CORE,),
        (
            "it lapses once that branch's pull request has been merged or closed",
            "stop and ask rather than pushing to a branch that no longer leads "
            "anywhere",
        ),
    ),
    Statement(
        "online-unsure-is-local",
        (CORE,),
        (
            "if you cannot tell whether you are in an online session, you are not in one",
        ),
    ),
    Statement(
        "online-push-at-boundary",
        (CORE,),
        ("Free of consent is not free of cost", "push at a natural boundary"),
    ),
    Statement(
        "exceptions-exactly-what-they-name",
        (OPENSPEC,),
        ("by exactly what they name, and nothing more",),
    ),
    Statement(
        "stack-submit",
        (OPENSPEC, ADVANCED_RUNS),
        (
            "a stack's own branches are the one widening",
            "stack/<change>/L<n>",
            "a request to submit a stack covers creating its "
            "`stack/<change>/L<n>` branches, pushing them and the change "
            "branch, and opening its pull requests",
        ),
    ),
    Statement(
        "stack-update",
        (OPENSPEC, ADVANCED_RUNS),
        (
            "bringing the unmerged layers up to `main` with `gh stack sync`",
            "a request to update a stack, one that names it, covers committing "
            "the requested fix on the lowest unmerged layer it belongs to",
            "a force push only with `--force-with-lease` and only to the "
            "stack's own branches",
        ),
    ),
    Statement(
        "stack-merge-own-request",
        (OPENSPEC, ADVANCED_RUNS),
        (
            "Merging any layer's pull request still needs its own request",
            "the cover for a layer's branch lapses once that layer's pull "
            "request is merged or closed",
        ),
    ),
    Statement(
        "loop-commits-each-scope",
        (OPENSPEC,),
        (
            "each review scope",
            "review fixes and records",
            "a commit per reviewed scope",
            "every other commit the task loop makes",
        ),
    ),
    Statement(
        "loop-start-is-consent",
        (OPENSPEC,),
        (
            "Starting the run is the consent: no further request is needed per scope",
            "a later run that resumes the loop commits the same way",
        ),
    ),
    Statement(
        "loop-never-main",
        (OPENSPEC,),
        (
            "It never applies on `main`, and it stops committing when the user "
            "says not to.",
        ),
    ),
    Statement(
        "loop-wave",
        (OPENSPEC, ADVANCED_RUNS),
        (
            "wave/<change>/WP-NNN",
            "git merge --no-ff",
            "deleting those sub-branches once merged",
        ),
    ),
    Statement(
        "loop-local-limits",
        (OPENSPEC, ADVANCED_RUNS),
        (
            "never a push of any branch",
            "a sub-branch included, an amend, a rebase, a force push, a pull "
            "request or any other merge",
        ),
    ),
    Statement(
        "loop-local-limits-serial",
        (OPENSPEC, "!advanced-runs"),
        (
            "locally it covers commits only",
            "never a push of any branch, an amend, a rebase, a force push, a pull "
            "request or any other merge",
        ),
    ),
    Statement(
        "loop-online-push",
        (OPENSPEC,),
        ("adds pushing to the session's own branch",),
    ),
    Statement(
        "standing-commit-answer",
        (OPENSPEC,),
        (_STANDING_EXCEPTION,),
    ),
    Statement(
        "standing-dont-commit",
        (OPENSPEC,),
        ('A "don\'t commit" in the session resolves every `commit` key to `ask`.',),
    ),
    Statement(
        "standing-without-answer",
        (OPENSPEC,),
        (
            "Without such an answer an archive, a walkthrough's edits and a "
            "proposed change are committed on request, like any other commit",
        ),
    ),
    Statement(
        "fu-start-is-request",
        (OPENSPEC, ADVANCED_RUNS),
        (
            _FULL_UNATTENDED_CONSENT,
            "Every other pull request still needs its own request.",
        ),
    ),
    Statement(
        "fu-start-is-request-no-stack",
        (OPENSPEC, "!advanced-runs"),
        (
            _FULL_UNATTENDED_CONSENT_NO_STACK,
            "Every other pull request still needs its own request.",
        ),
    ),
    Statement(
        "fu-adds-outside-loop",
        (OPENSPEC,),
        (
            "It is a third named exception to the local commit rule",
            "what the implement loop's leaves out: the run's own commits outside "
            "the task loop -- `openspec-ship`'s commit of the change folder, the "
            "archive's commit and the commits that get its CI green -- its push "
            "and its pull request",
        ),
    ),
    Statement(
        "fu-never-main",
        (OPENSPEC,),
        (
            'It never applies on `main`, and an earlier "don\'t push" or "don\'t '
            'commit" in the session still holds.',
        ),
    ),
    Statement(
        "fu-lapse",
        (OPENSPEC,),
        (
            "It lapses as the online default does, once the branch's pull request "
            "has been merged or closed: before every push the run checks that pull "
            "request, with `gh pr list --head <branch> --state all` or "
            "`gh pr view`, and where one was merged or closed it stops and asks "
            "rather than pushing.",
        ),
    ),
)

# The files that act on the rules, each with the module that carries it:
# `CLAUDE.md` and the change-workflow skill are the core-kind `agents`
# module's, the references under it and the openspec-* skills `openspec`'s.
LINK_FILES: tuple[tuple[str, str], ...] = (
    (CLAUDE, CORE),
    (f"{SKILLS}/change-workflow/SKILL.md", CORE),
    (f"{SKILLS}/change-workflow/references/full-unattended.md", OPENSPEC),
    (f"{SKILLS}/change-workflow/references/standing-answers.md", OPENSPEC),
    (f"{SKILLS}/openspec-apply/SKILL.md", OPENSPEC),
    (f"{SKILLS}/openspec-ship/SKILL.md", OPENSPEC),
    (f"{SKILLS}/openspec-walkthrough/SKILL.md", OPENSPEC),
)


def flatten(text: str) -> str:
    """The text as the phrases are matched against: template marker lines
    dropped, blockquote markers stripped and whitespace collapsed."""
    lines = (
        _QUOTE_RE.sub("", line)
        for line in text.splitlines()
        if not _MARKER_RE.match(line)
    )
    return " ".join(" ".join(lines).split())


def split_section(text: str) -> tuple[str | None, str]:
    """The `## Commits, pushes and pull requests` section, up to the next
    second-level heading, and the rest of the text; None when there is no
    such section."""
    inside: list[str] = []
    outside: list[str] = []
    found = False
    on = False
    for line in text.splitlines():
        if _SECOND_LEVEL_RE.match(line):
            on = line.rstrip() == HEADING
            found = found or on
        (inside if on else outside).append(line)
    return ("\n".join(inside) if found else None), "\n".join(outside)


def is_selected(module: str, modules: Collection[str] | None) -> bool:
    """Whether a module's statements and files are held: `core` always, any
    other where the selection names it or there is no selection. A name with
    a leading `!` is held where the selection leaves its module out."""
    if module.startswith("!"):
        return modules is None or module[1:] not in modules
    return module == CORE or modules is None or module in modules


def applies(statement: Statement, modules: Collection[str] | None) -> bool:
    """Whether a statement is held: every module it names is held."""
    return all(is_selected(module, modules) for module in statement.modules)


def read_selection(root: Path) -> frozenset[str] | None:
    """The `modules` list of the answers file, or None where there is no
    answers file (the template, which carries every module). Raises
    ValueError for a file that is not TOML or whose list is not strings."""
    answers = root / ANSWERS
    if not answers.is_file():
        return None
    try:
        data = tomllib.loads(answers.read_text(encoding="utf-8"))
    except (tomllib.TOMLDecodeError, UnicodeDecodeError) as error:
        raise ValueError(f"is not valid TOML: {error}") from error
    modules = data.get("modules")
    if not isinstance(modules, list) or not all(isinstance(m, str) for m in modules):
        raise ValueError("has no `modules` list of strings")
    return frozenset(modules)


def copies(text: str, statements: Sequence[Statement]) -> list[Statement]:
    """The statements the text copies: one of their phrases of
    `SIGNATURE_LENGTH` characters or more, or every one of their phrases."""
    flat = flatten(text)
    return [
        s
        for s in statements
        if any(len(p) >= SIGNATURE_LENGTH and p in flat for p in s.phrases)
        or all(p in flat for p in s.phrases)
    ]


def module_blocks(text: str, module: str) -> str | None:
    """The lines inside the given module's `module:begin` blocks, or None
    where the text carries no such block (a rendered file)."""
    kept: list[str] = []
    open_blocks: list[bool] = []
    found = False
    for line in text.splitlines():
        marker = _BLOCK_RE.match(line)
        if marker:
            if marker["verb"] == "begin":
                ours = marker["module"] == module and not marker["neg"]
                found = found or ours
                open_blocks.append(ours)
            elif open_blocks:
                open_blocks.pop()
            continue
        if any(open_blocks):
            kept.append(line)
    return "\n".join(kept) if found else None


def may_name(file: Path, root: Path) -> bool:
    """Whether the skills contract keeps `file` from linking outside the
    skills root: a file under a skill's `references/`, a `SKILL.md` whose
    skill directory holds any other file, or the `SKILL.md` of a skill in
    `NAMED_ALWAYS`, whatever the selection left beside it."""
    try:
        parts = file.relative_to(root / SKILLS).parts
    except ValueError:
        return False
    if len(parts) >= 3 and parts[1] == "references":
        return True
    if len(parts) == 2 and parts[1] == "SKILL.md":
        if parts[0] in NAMED_ALWAYS:
            return True
        skill = file.parent
        return any(p.is_file() and p != file for p in skill.rglob("*"))
    return False


def links_to_section(text: str, file: Path, root: Path) -> bool:
    """Whether the text, read from `file`, refers to AGENTS.md's section: a
    link that resolves to it, or, where `may_name` holds, its backticked
    path."""
    if NAMED in text and may_name(file, root):
        return True
    expected = (root / AGENTS).resolve()
    for match in _LINK_RE.finditer(text):
        target = (match.group(1) or match.group(2)).strip()
        path, _, anchor = target.partition("#")
        if anchor == ANCHOR and path and (file.parent / path).resolve() == expected:
            return True
    return False


def check_agents_md(text: str, statements: Sequence[Statement]) -> list[Finding]:
    """AGENTS.md states each statement in its section and nowhere else."""
    findings: list[Finding] = []
    section, rest = split_section(text)
    if section is None:
        findings.append(Finding(AGENTS, f"has no '{HEADING}' section"))
    flat = flatten(section or "")
    for statement in statements:
        missing = [p for p in statement.phrases if p not in flat]
        if missing:
            quoted = "; ".join(f'"{p}"' for p in missing)
            findings.append(
                Finding(
                    AGENTS,
                    f"its '{HEADING}' section does not state '{statement.id}': "
                    f"missing {quoted}",
                )
            )
    blocks = module_blocks(section or "", OPENSPEC)
    if blocks is not None:
        inside = flatten(blocks)
        for statement in statements:
            if OPENSPEC not in statement.modules:
                continue
            if all(p in flat for p in statement.phrases) and not all(
                p in inside for p in statement.phrases
            ):
                findings.append(
                    Finding(
                        AGENTS,
                        f"states '{statement.id}' outside the openspec module's "
                        "blocks of its section",
                    )
                )
    for statement in copies(rest, statements):
        findings.append(
            Finding(
                AGENTS,
                f"restates '{statement.id}' outside its '{HEADING}' section",
            )
        )
    return findings


def _instruction_files(root: Path) -> list[Path]:
    files = [root / CLAUDE] if (root / CLAUDE).is_file() else []
    skills = root / SKILLS
    if skills.is_dir():
        files.extend(sorted(skills.rglob("*.md")))
    return files


def check(root: Path) -> list[Finding]:
    """Every finding for the repository at `root`."""
    try:
        modules = read_selection(root)
    except ValueError as error:
        return [Finding(ANSWERS, str(error))]
    statements = [s for s in STATEMENTS if applies(s, modules)]
    agents = root / AGENTS
    if agents.is_file():
        findings = check_agents_md(agents.read_text(encoding="utf-8"), statements)
    else:
        findings = [Finding(AGENTS, "does not exist")]
    for path in _instruction_files(root):
        relative = path.relative_to(root).as_posix()
        for statement in copies(path.read_text(encoding="utf-8"), statements):
            findings.append(
                Finding(
                    relative,
                    f"restates '{statement.id}'; link to {AGENTS}#{ANCHOR} instead",
                )
            )
    for relative, module in LINK_FILES:
        if not is_selected(module, modules):
            continue
        path = root / relative
        if not path.is_file():
            findings.append(
                Finding(relative, f"does not exist; it must link to {AGENTS}#{ANCHOR}")
            )
        elif not links_to_section(path.read_text(encoding="utf-8"), path, root):
            named = f" or name it as {NAMED}" if may_name(path, root) else ""
            findings.append(
                Finding(relative, f"does not link to {AGENTS}#{ANCHOR}{named}")
            )
    return findings


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="consent_rules",
        description=(
            "Check that AGENTS.md states the commit, push and pull-request "
            "rules once, and that every other instruction file links to them."
        ),
    )
    parser.add_argument(
        "--root",
        type=Path,
        default=Path(__file__).resolve().parents[2],
        help="the repository whose instruction files are checked",
    )
    args = parser.parse_args(argv)
    findings = check(args.root)
    for finding in findings:
        print(finding, file=sys.stderr)
    if findings:
        return 1
    print("Consent rules contract passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
