"""Which tracked documents a change may have made stale.

`affected_documents` lists every tracked document that names a changed
path, a changed skill or an extra term, with the terms it matched. It is
pure: it reads neither Git nor the file system, so each selection rule is a
plain unit test. See docs/development/agent-tooling.md.

What counts as a document: a tracked `*.md` under `docs/`, every
`README.md` and `ARCHITECTURE.md`, `AGENTS.md` and `CLAUDE.md`, every `*.md`
under `.agents/skills/`, and every `*.md` under `openspec/specs/`, the
tracked record of what each capability does. Nothing in a planning home is a
document, whatever its name: neither the gitignored `docs/untracked/` nor a
change folder under `openspec/changes/`, active or archived -- the archive
is tracked as a record, never as a document anything cites.

A term matches where it is not directly preceded or followed by a letter,
digit, `_` or `-`. Two terms are narrower. A skill name matches only in
backticks or directly after `skills/`, because several are ordinary words;
and a changed path with no directory, at the repository root, other than
the manifests and lockfiles named below, matches only as the target of a
Markdown link -- `[text](target)` or a `[label]: target` definition,
without its `#fragment` or `?query` -- that resolves to it from
the linking document (a target starting with `/` resolves from the
repository root, and one with a URL scheme resolves to nothing), or, in a
document that itself sits at the root, also wherever `/` does not directly
precede it. A changed path with a directory matches by the plain rule or
through such a link, so `../development/b.md` finds `docs/development/b.md`
from `docs/agents/`. So does a root-level manifest or lockfile, though it has
no directory: `pyproject.toml`, `package.json`, `pnpm-workspace.yaml`,
`MODULE.bazel`, `uv.lock`, `pnpm-lock.yaml` and `MODULE.bazel.lock`, which
prose names by file name, unlike `README.md` or `Makefile`, which keep the
link-only rule. A skill name or root-level path that is also an extra
term matches by the plain rule of that term. A document is never listed for
its own path, and a file under `.agents/skills/<name>/` is never listed for
the term `<name>`.

For each changed path the nearest tracked `README.md` is listed too,
tagged `README of <path>`: the walk starts in the path's own directory and
climbs, and stops before the repository root, whose `README.md` describes
the whole repository rather than the changed code. It skips a `README.md`
inside a planning home and climbs on. The nearest tracked
`ARCHITECTURE.md`, a component's map for agents, is found the same way and
tagged `ARCHITECTURE of <path>`.

The command line gathers the inputs with Git. Run it from the repository
root, where `tools` imports as a package:

    uv run python -m tools.agents.doc_impact [--base <rev>] [--path <p>]... \\
        [--term <t>]...

It prints one line per document, sorted by path: the document, `changed`,
`unchanged` or `-`, and the terms it names, joined by ", ", separated by
tabs. With `--base`, the branch's diff against `<rev>` adds to the changed
paths, and a document is `changed` when that diff touches it; without, its
status is `-`. It exits 0, also when nothing matches, and 2 when a Git call
fails.
"""

from __future__ import annotations

import argparse
import functools
import posixpath
import re
import subprocess
import sys
from collections.abc import Callable, Iterable, Mapping, Sequence
from pathlib import Path, PurePosixPath

SKILLS_ROOT = ".agents/skills"
SPECS_ROOT = "openspec/specs"
_PLANNING_HOMES = ("docs/untracked/", "openspec/changes/")
_README = "README.md"
_ARCHITECTURE = "ARCHITECTURE.md"
_DOCUMENT_NAMES = (_README, _ARCHITECTURE, "AGENTS.md", "CLAUDE.md")
# The root-level paths a document names in prose, unlike `README.md` or
# `Makefile`: the dependency manifests and their lockfiles.
_ROOT_MANIFESTS = frozenset(
    {
        "pyproject.toml",
        "package.json",
        "pnpm-workspace.yaml",
        "MODULE.bazel",
        "uv.lock",
        "pnpm-lock.yaml",
        "MODULE.bazel.lock",
    }
)


def is_document(path: str) -> bool:
    """Whether a tracked path is a document for the documentation duty."""
    if not path.endswith(".md") or path.startswith(_PLANNING_HOMES):
        return False
    if PurePosixPath(path).name in _DOCUMENT_NAMES:
        return True
    if path.startswith((f"{SKILLS_ROOT}/", f"{SPECS_ROOT}/")):
        return True
    return path.startswith("docs/")


def skill_names(changed_paths: Iterable[str]) -> set[str]:
    """The names of the skills that own a changed path under
    `.agents/skills/<name>/`."""
    names = set()
    for path in changed_paths:
        parts = PurePosixPath(path).parts
        if len(parts) > 3 and "/".join(parts[:2]) == SKILLS_ROOT:
            names.add(parts[2])
    return names


def _excluded(document: str, term: str) -> bool:
    """A document says nothing about its own path, and a skill's files say
    nothing about the skill's own name."""
    return document == term or document.startswith(f"{SKILLS_ROOT}/{term}/")


_INLINE_LINK = re.compile(
    r"\[(?:[^\[\]]|\[[^\[\]]*\])*\]"
    r"\(\s*<?([^)\s>]*)>?"
    r"(?:\s+(?:\"[^\"]*\"|'[^']*'|\([^()]*\)))?\s*\)"
)
_LINK_DEFINITION = re.compile(r"^ {0,3}\[(?!\^)[^\]]+\]:\s*<?([^\s>]+)>?", re.MULTILINE)
_URL_SCHEME = re.compile(r"[A-Za-z][A-Za-z0-9+.-]*:")

Targets = Callable[[], set[str]]
Matcher = Callable[[str, str, Targets], bool]
_FLAGS = frozenset({"root", "link"})


def link_targets(document: str, text: str) -> set[str]:
    """The repository-relative paths the Markdown links in `text` resolve to.

    Reads inline links, `[text](target)` with an optional quoted or
    parenthesized title, and reference definitions, `[label]: target` at the
    start of a line, up to three spaces in. Link text may hold one level of
    nested brackets; a deeper level, a target with parentheses of its own and
    a footnote definition, `[^label]: ...`, are not links. A target's
    `#fragment` and `?query` are dropped; a target with a URL scheme, or with
    nothing left, resolves to nothing. A target starting with `/` resolves
    from the repository root, any other from `document`'s directory. Pure
    string work: no path is looked up.
    """
    base = posixpath.dirname(document)
    resolved = set()
    for found in [*_INLINE_LINK.findall(text), *_LINK_DEFINITION.findall(text)]:
        target = re.split(r"[#?]", found, maxsplit=1)[0]
        if not target or _URL_SCHEME.match(target):
            continue
        if target.startswith("/"):
            resolved.add(posixpath.normpath(target.lstrip("/") or "."))
        else:
            resolved.add(posixpath.normpath(posixpath.join(base, target)))
    return resolved


def _matchers(
    changed_paths: Iterable[str], extra_terms: Iterable[str]
) -> dict[str, Matcher]:
    """Maps each term to a function of a document's path, its text and a
    function returning its link targets, that says whether the document
    names it.

    A term from more than one source matches by the broadest of them: an
    extra term, a path with a directory or a root-level manifest or lockfile,
    by the plain word boundary; a skill name only in backticks or after
    `skills/`; any other root-level path only
    as a link resolving to it, or, in a document at the root, also by the
    same boundary but never after `/`. A changed path of either kind also
    matches as a link resolving to it.
    """
    paths = list(filter(None, changed_paths))
    extras = [term for term in extra_terms if term]
    boundary = r"(?<![\w-]){}(?![\w-])"
    no_slash = r"(?<![\w/-]){}(?![\w-])"
    skill = r"`{0}`|(?<![\w-])skills/{0}(?![\w-])"
    forms: dict[str, set[str]] = {}
    for name in skill_names(paths):
        forms.setdefault(name, set()).add(skill)
    for path in paths:
        plain = "/" in path or path in _ROOT_MANIFESTS
        forms.setdefault(path, set()).add(boundary if plain else "root")
        forms[path].add("link")
    for term in extras:
        forms.setdefault(term, set()).add(boundary)
    matchers: dict[str, Matcher] = {}
    for term, known in sorted(forms.items()):
        patterns = [f.format(re.escape(term)) for f in sorted(known) if f not in _FLAGS]
        rooted = re.compile(no_slash.format(re.escape(term)))
        matchers[term] = _matcher(
            term,
            re.compile("|".join(patterns)) if patterns else None,
            rooted if "root" in known and boundary not in known else None,
            "link" in known,
        )
    return matchers


def _matcher(
    term: str,
    pattern: re.Pattern[str] | None,
    rooted: re.Pattern[str] | None,
    linked: bool,
) -> Matcher:
    """A matcher for `term`: `pattern` anywhere; `rooted` in a document at
    the repository root; and when `linked`, a link resolving to `term`
    anywhere. `targets` returns the document's link targets, which the caller
    parses at most once per document."""

    def matches(document: str, text: str, targets: Targets) -> bool:
        if pattern is not None and pattern.search(text):
            return True
        if rooted is not None and "/" not in document and rooted.search(text):
            return True
        return linked and term in targets()

    return matches


def nearest_document(
    path: str, tracked: Iterable[str], name: str = _README
) -> str | None:
    """The first tracked `name` -- `README.md` unless given -- in the
    directories from `path`'s own upward, never the repository root's; None
    when there is none.

    A `name` file inside a planning home is skipped and the walk climbs on,
    as it is no document. A path that is itself that document has none: a
    document says nothing about its own path.
    """
    known = set(tracked)
    for directory in PurePosixPath(path).parents:
        if directory == PurePosixPath("."):
            return None
        nearest = str(directory / name)
        if nearest in known and not nearest.startswith(_PLANNING_HOMES):
            return None if nearest == path else nearest
    return None


def affected_documents(
    documents: Mapping[str, str],
    changed_paths: Iterable[str],
    terms: Iterable[str],
) -> dict[str, list[str]]:
    """Maps each document that names a term to the sorted terms it names.

    `documents` maps tracked paths to their text; a path that is not a
    document is ignored. `changed_paths` are searched as terms, as are the
    skill names they imply and the extra `terms`, each by its own rule (see
    the module docstring). The nearest README and ARCHITECTURE.md of each
    changed path are listed under the tags `README of <path>` and
    `ARCHITECTURE of <path>`.
    """
    changed = list(changed_paths)
    wanted = _matchers(changed, terms)
    affected: dict[str, list[str]] = {}
    for path, text in documents.items():
        if not is_document(path):
            continue
        targets = functools.cache(functools.partial(link_targets, path, text))
        matched = [
            term
            for term, matches in wanted.items()
            if not _excluded(path, term) and matches(path, text, targets)
        ]
        if matched:
            affected[path] = matched
    for changed_path in changed:
        for name, tag in ((_README, "README"), (_ARCHITECTURE, "ARCHITECTURE")):
            nearest = nearest_document(changed_path, documents, name)
            if nearest is not None:
                tags = {*affected.get(nearest, []), f"{tag} of {changed_path}"}
                affected[nearest] = sorted(tags)
    return affected


def _git(root: Path, *args: str) -> list[str]:
    """The NUL-separated entries a Git command prints at `root`. Raises
    RuntimeError with Git's own message when the call fails."""
    try:
        done = subprocess.run(
            ["git", *args],
            cwd=root,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            check=False,
        )
    except OSError as error:
        raise RuntimeError(f"cannot run git: {error}") from error
    if done.returncode != 0:
        detail = done.stderr.strip() or f"exit status {done.returncode}"
        raise RuntimeError(f"git {' '.join(args)}: {detail}")
    return [entry for entry in done.stdout.split("\0") if entry]


def _repository_root() -> Path:
    """The root of the repository the current directory is in."""
    top = _git(Path.cwd(), "rev-parse", "--show-toplevel")
    return Path(top[0].rstrip("\n"))


def _read_documents(root: Path, tracked: Iterable[str]) -> dict[str, str]:
    """The text of every tracked document; a path that cannot be read, such
    as one deleted from the working tree, is left out."""
    documents: dict[str, str] = {}
    for path in tracked:
        if not is_document(path):
            continue
        try:
            documents[path] = (root / path).read_text(
                encoding="utf-8", errors="replace"
            )
        except OSError:
            continue
    return documents


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="doc_impact",
        description="List the tracked documents a change may have made stale.",
    )
    parser.add_argument("--base", metavar="REV", help="mark documents against REV")
    parser.add_argument(
        "--path", action="append", default=[], help="a changed path (repeatable)"
    )
    parser.add_argument(
        "--term", action="append", default=[], help="an extra term (repeatable)"
    )
    args = parser.parse_args(argv)
    if args.base is not None and (not args.base or args.base.startswith("-")):
        parser.error("--base expects a revision, not an option")

    try:
        root = _repository_root()
        tracked = _git(root, "ls-files", "-z")
        diff = (
            _git(
                root, "diff", "--name-only", "--no-renames", "-z", f"{args.base}...HEAD"
            )
            if args.base is not None
            else []
        )
    except RuntimeError as error:
        print(f"doc_impact: {error}", file=sys.stderr)
        return 2

    branch_paths = set(diff)
    documents = _read_documents(root, tracked)
    affected = affected_documents(documents, [*args.path, *diff], args.term)
    for path in sorted(affected):
        if args.base is None:
            status = "-"
        else:
            status = "changed" if path in branch_paths else "unchanged"
        print(f"{path}\t{status}\t{', '.join(affected[path])}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
