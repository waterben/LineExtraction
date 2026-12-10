"""Which work packages of a change may run at the same time.

A wave is the set of work packages a run executes in parallel, each in a
git worktree of its own on a sub-branch of the change branch. Waves run only
with the `advanced-runs` module: without it a run executes one work package
at a time, taking each next one with `next --max=1`. Two work packages may
share a wave only where their declared footprints -- the `Touches:` lines of
their groups in `tasks.md` -- do not overlap, because two implementers
writing the same file would merge over each other.

    uv run python -m tools.planning.waves next <folder> --max=<n>
    uv run python -m tools.planning.waves outside <folder> <WP-NNN> <path>...
    uv run python -m tools.planning.waves held <folder>
    uv run python -m tools.planning.waves deps <folder>

`next` prints the next wave, one work package per line in work-package
order, and nothing where no work package can run. The folder and the paths
given to `outside` must be spelled the same way -- the task loop passes
`openspec/changes/<name>` beside `git diff --name-only` output, both
repository-relative -- since a path is matched against the folder as given. `outside` prints each
given path the work package's footprint does not cover, and exits 1 where
it prints any, so the loop can refuse to merge a sub-branch that reached
beyond its own files.

`held` prints each unfinished work package a parking keeps from running,
a tab, and the parked work packages it reaches; a parked one is listed
with itself. `deps` prints each `Depends:` entry -- the dependent, a tab,
the entry, a tab -- and the paths the two footprints share, `disjoint`
where they share none, `undeclared` where either has no footprint, or
`missing` where the work package it names does not exist -- so a refine
pass can ask whether the dependency is real.

A `Depends:` entry is a whole work package, `WP-NNN`, met once every task
of it is ticked and it is not parked, or one task of it, `N.M`, met once
that work package's tasks up to and including `N.M` are ticked -- and,
where that work package is parked, only while each of its parkings is
scoped to a later task, `N.K <title>` with K after M. A parking scoped to
the whole work package, `WP-NNN <title>`, came in a review or fix step,
whose stash may hold fixes to the tasks needed. A met dependency never
holds a work package back.

Only the `lean` and `poc` schemas run waves: a `strict` or `spec-driven`
change, the schemas for work under characterization, runs serially, so
this module refuses one, naming its schema.
"""

from __future__ import annotations

import argparse
import re
import sys
from collections.abc import Sequence
from pathlib import Path, PurePosixPath

from tools.planning import change_settings, decisions, task_format

# The schemas whose groups are work packages, and so the only ones a wave
# can be computed for.
WAVE_SCHEMAS = ("lean", "poc")

_GROUP_RE = re.compile(r"^## (\d+)\. WP-(\d{3}) (\S.*)$")
_TASK_RE = re.compile(r"^- \[([ xX])\] (\d+)\.(\d+) ")

# The change's own files that are written on the change branch alone, never
# on a wave's sub-branch, whatever a footprint covers.
CHANGE_BRANCH_FILES = (decisions.FILENAME, "review.md")


class Dependency:
    """One `Depends:` entry: the work package it names, and the last of its
    tasks it needs, or None where it needs all of them."""

    def __init__(self, number: int, upto: int | None, text: str) -> None:
        self.number = number
        self.upto = upto
        self.text = text


class WorkPackage:
    """One group of a `lean` or `poc` tasks.md: its number, its title, what
    it depends on, the footprint it declared, and its tasks, each as its
    number within the group and whether it is ticked."""

    def __init__(self, number: int, title: str) -> None:
        self.number = number
        self.title = title
        self.depends: list[Dependency] = []
        self.touches: list[str] | None = None
        self.tasks: list[tuple[int, bool]] = []

    @property
    def unticked(self) -> int:
        return sum(1 for _, ticked in self.tasks if not ticked)

    @property
    def name(self) -> str:
        return f"WP-{self.number:03d}"

    def __repr__(self) -> str:  # pragma: no cover - debugging aid
        return f"<{self.name} unticked={self.unticked} touches={self.touches}>"


def _schema(folder: Path) -> str:
    if not folder.is_dir():
        raise ValueError(f"no such folder: {folder}")
    if not (folder / change_settings.CONFIG).is_file():
        raise ValueError(
            f"no {change_settings.CONFIG} in {folder}: not a change folder"
        )
    schema = task_format.change_schema(folder)
    if schema not in WAVE_SCHEMAS:
        raise ValueError(
            f"schema '{schema}' runs one work package at a time: "
            f"a wave needs {' or '.join(WAVE_SCHEMAS)}"
        )
    return schema


def work_packages(folder: Path, covers: bool = True) -> list[WorkPackage]:
    """The work packages of the change's tasks.md, in file order. `covers`
    is passed on to `task_format.group_touches`, which no longer reads it:
    the `Touches:` line is found after `Depends:`, or after a `Covers:` line
    where the group has one, whatever the schema."""
    text = (folder / "tasks.md").read_text(encoding="utf-8")
    lines = text.splitlines()
    found: list[WorkPackage] = []
    current: WorkPackage | None = None
    for idx, line in enumerate(lines):
        heading = _GROUP_RE.match(line)
        if heading:
            current = WorkPackage(int(heading.group(1)), heading.group(3))
            found.append(current)
            _read_lines(current, lines, idx, covers)
            continue
        task = _TASK_RE.match(line)
        if task and current is not None:
            current.tasks.append((int(task.group(3)), task.group(1) != " "))
    return found


def _read_lines(
    package: WorkPackage, lines: list[str], start: int, covers: bool
) -> None:
    """The `Depends:` and `Touches:` lines under one group's heading. The
    footprint is read by `task_format.group_touches`, the same reader the
    check uses, so a line the check never validated cannot decide a wave;
    a malformed one leaves the footprint undeclared."""
    for line in lines[start + 1 :]:
        if line.startswith("## ") or line.startswith("- ["):
            break
        depends = task_format.DEPENDS_RE.match(line)
        if depends:
            for raw in depends.group(1).split(","):
                entry = raw.strip()
                ref = task_format.WP_REF_RE.match(entry)
                task_ref = task_format.TASK_REF_RE.match(entry)
                if ref:
                    package.depends.append(Dependency(int(ref.group(1)), None, entry))
                elif task_ref:
                    package.depends.append(
                        Dependency(
                            int(task_ref.group(1)), int(task_ref.group(2)), entry
                        )
                    )
    touches = task_format.group_touches(lines, start, covers)
    if touches:
        package.touches = task_format.touches_entries(touches[1])


def parkings(folder: Path) -> dict[int, list[int | None]]:
    """The work packages a `parked` entry of the change's decision log
    names, each with where its parkings came: the task, by its number within
    the group, for an `N.M <title>` scope, and None for a `WP-NNN <title>`
    scope -- a parking in a review or fix step, or one that did not say."""
    log = folder / decisions.FILENAME
    if not log.is_file():
        return {}
    found: dict[int, list[int | None]] = {}
    for entry in decisions.entries(log.read_text(encoding="utf-8")):
        if entry.status != "parked":
            continue
        scope = entry.scope.strip()
        whole = re.match(r"^WP-(\d{3})\b", scope)
        task = re.match(r"^(\d+)\.(\d+)\b", scope)
        if whole:
            found.setdefault(int(whole.group(1)), []).append(None)
        elif task:
            found.setdefault(int(task.group(1)), []).append(int(task.group(2)))
    return found


def parked(folder: Path) -> set[int]:
    """The numbers of the work packages a `parked` entry of the change's
    decision log names, by its `WP-NNN <title>` or `N.M <title>` scope."""
    return set(parkings(folder))


def _met(
    dependency: Dependency,
    by_number: dict[int, WorkPackage],
    stopped: dict[int, list[int | None]],
) -> bool:
    """Whether a dependency is met. One naming a work package the file does
    not hold is left to the format check, which reports it. A task
    dependency on a parked work package is met only where every parking of
    it came in a later task: one scoped to the whole package came in a
    review or fix step, and its stash may hold fixes to the tasks needed."""
    found = by_number.get(dependency.number)
    if found is None:
        return True
    if dependency.upto is None:
        return found.unticked == 0 and found.number not in stopped
    needed = [ticked for index, ticked in found.tasks if index <= dependency.upto]
    if not all(needed):
        return False
    upto = dependency.upto
    return all(
        task is not None and task > upto for task in stopped.get(found.number, [])
    )


def _reaches(
    package: WorkPackage,
    by_number: dict[int, WorkPackage],
    stopped: dict[int, list[int | None]],
    seen: set[int] | None = None,
) -> set[int]:
    """The parked work packages that hold this one: itself where it is
    parked, and those its unmet dependencies reach, directly or through
    another work package's unmet dependency."""
    seen = set() if seen is None else seen
    if package.number in seen:
        return set()
    seen.add(package.number)
    found = {package.number} if package.number in stopped else set()
    for dependency in package.depends:
        if _met(dependency, by_number, stopped):
            continue
        other = by_number.get(dependency.number)
        if other is not None:
            found |= _reaches(other, by_number, stopped, seen)
    return found


def _overlaps(one: list[str], other: list[str]) -> bool:
    """Whether two footprints share a path. Two entries overlap where the
    text of one before its first wildcard is a string prefix of the
    other's, which is what makes `tools/a/` and `tools/a/*.py` one wave."""
    for left in one:
        for right in other:
            head_left = re.split(r"[*?\[]", left, maxsplit=1)[0]
            head_right = re.split(r"[*?\[]", right, maxsplit=1)[0]
            if head_left.startswith(head_right) or head_right.startswith(head_left):
                return True
    return False


def next_wave(folder: Path, limit: int) -> list[str]:
    """The names of the work packages the next wave runs, in work-package
    order, and an empty list where none can run."""
    schema = _schema(folder)
    if limit < 1:
        raise ValueError(f"invalid parallel limit {limit}: expected a positive integer")
    packages = work_packages(folder, covers=schema == "lean")
    by_number = {package.number: package for package in packages}
    stopped = parkings(folder)
    runnable: list[WorkPackage] = []
    for package in packages:
        if package.unticked == 0 or package.number in stopped:
            continue
        if not all(_met(d, by_number, stopped) for d in package.depends):
            continue
        runnable.append(package)
    wave: list[WorkPackage] = []
    for package in runnable:
        if not wave:
            wave.append(package)
            if package.touches is None:
                # No footprint: nothing can be known to be disjoint from it.
                break
            continue
        if package.touches is None:
            continue
        if any(
            taken.touches is None or _overlaps(package.touches, taken.touches)
            for taken in wave
        ):
            continue
        wave.append(package)
        if len(wave) == limit:
            break
    return [package.name for package in wave[:limit]]


def held(folder: Path) -> list[tuple[str, list[str]]]:
    """Each unfinished work package a parking holds, in work-package order,
    with the parked work packages it reaches."""
    schema = _schema(folder)
    packages = work_packages(folder, covers=schema == "lean")
    by_number = {package.number: package for package in packages}
    stopped = parkings(folder)
    found: list[tuple[str, list[str]]] = []
    for package in packages:
        if package.unticked == 0 and package.number not in stopped:
            continue
        reached = _reaches(package, by_number, stopped)
        if reached:
            found.append((package.name, [f"WP-{n:03d}" for n in sorted(reached)]))
    return found


def _shared(one: list[str], other: list[str]) -> list[str]:
    """The entries of two footprints that overlap: the first footprint's,
    then the second's, each once."""
    shared: list[str] = []
    for entry in one:
        if any(_overlaps([entry], [right]) for right in other):
            shared.append(entry)
    for entry in other:
        if entry not in shared and any(_overlaps([left], [entry]) for left in one):
            shared.append(entry)
    return shared


def deps(folder: Path) -> list[tuple[str, str, str]]:
    """Each `Depends:` entry, in work-package order: the dependent, the
    entry as written, and what the two footprints share."""
    schema = _schema(folder)
    packages = work_packages(folder, covers=schema == "lean")
    by_number = {package.number: package for package in packages}
    found: list[tuple[str, str, str]] = []
    for package in packages:
        for dependency in package.depends:
            other = by_number.get(dependency.number)
            if other is None:
                found.append((package.name, dependency.text, "missing"))
                continue
            if package.touches is None or other.touches is None:
                found.append((package.name, dependency.text, "undeclared"))
                continue
            shared = _shared(package.touches, other.touches)
            found.append(
                (package.name, dependency.text, ", ".join(shared) or "disjoint")
            )
    return found


def outside(folder: Path, name: str, paths: Sequence[str]) -> list[str]:
    """The given paths the work package's footprint does not cover, in the
    order they were given. The change's own `tasks.md` is always covered,
    since every sub-branch carries its ticks; its `review.md` and
    `decisions.md` never are, since they are written on the change branch
    alone and would merge over each other."""
    schema = _schema(folder)
    packages = {
        package.name: package
        for package in work_packages(folder, covers=schema == "lean")
    }
    package = packages.get(name)
    if package is None:
        raise ValueError(
            f"no {name} in {folder / 'tasks.md'}: "
            f"it holds {', '.join(packages) or 'no work package'}"
        )
    prefix = folder.as_posix().rstrip("/")
    entries = package.touches or []
    found: list[str] = []
    for path in paths:
        posix = PurePosixPath(path).as_posix()
        if posix == f"{prefix}/tasks.md":
            continue
        if posix.startswith(f"{prefix}/") and PurePosixPath(posix).name in (
            CHANGE_BRANCH_FILES
        ):
            found.append(path)
            continue
        if not task_format.covered(posix, entries):
            found.append(path)
    return found


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="waves",
        description="The work packages of a change that may run at once.",
    )
    sub = parser.add_subparsers(dest="command", required=True)
    nxt = sub.add_parser("next", help="print the next wave")
    nxt.add_argument("folder", type=Path, help="the change folder")
    nxt.add_argument(
        "--max", type=int, default=1, help="the most work packages the wave may hold"
    )
    out = sub.add_parser("outside", help="print the paths a footprint does not cover")
    out.add_argument("folder", type=Path, help="the change folder")
    out.add_argument("work_package", help="the work package, as WP-NNN")
    out.add_argument("paths", nargs="+", help="the paths the sub-branch changed")
    hold = sub.add_parser("held", help="print the work packages a parking holds")
    hold.add_argument("folder", type=Path, help="the change folder")
    dep = sub.add_parser("deps", help="print each dependency and what it shares")
    dep.add_argument("folder", type=Path, help="the change folder")
    args = parser.parse_args(argv)
    try:
        if args.command == "next":
            for name in next_wave(args.folder, args.max):
                print(name)
        elif args.command == "held":
            for name, reached in held(args.folder):
                print(f"{name}\t{', '.join(reached)}")
        elif args.command == "deps":
            for name, entry, shared in deps(args.folder):
                print(f"{name}\t{entry}\t{shared}")
        else:
            uncovered = outside(args.folder, args.work_package, args.paths)
            for path in uncovered:
                print(path)
            if uncovered:
                return 1
    except ValueError as error:
        print(error, file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":  # pragma: no cover - CLI entry point
    raise SystemExit(main())
