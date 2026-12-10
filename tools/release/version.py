"""A release's version: the date it was cut, and a counter for that day.

A release is `YYYY.MM.DD.N`, tagged `v<version>`: the first of a day is
`.0`, the next `.1`, and so on. The version lives in the tag and in the
artifacts built for it, never in a committed file -- every file that
declares one says `0.0.0`, and the release stamps its own copy.

    python3 -m tools.release.version next [--date YYYY-MM-DD]
    python3 -m tools.release.version check <version>
    python3 -m tools.release.version pep440 <version>

`next` prints the first version of the day that no `v*` tag names yet;
`check` exits 1 unless the version is well formed and untagged; `pep440`
prints the form a wheel's file name carries, without leading zeros.
"""

from __future__ import annotations

import argparse
import datetime
import re
import subprocess
import sys
from collections.abc import Iterable, Sequence

_VERSION_RE = re.compile(r"^(\d{4})\.(\d{2})\.(\d{2})\.(0|[1-9]\d*)$")


class VersionError(ValueError):
    """A version that is malformed, names no real date, or is taken."""


def parse(version: str) -> tuple[datetime.date, int]:
    """The date and counter of a version; raises VersionError if it has no
    such form or names no real date."""
    match = _VERSION_RE.match(version)
    if match is None:
        raise VersionError(f"{version!r} is not YYYY.MM.DD.N")
    year, month, day, counter = (int(part) for part in match.groups())
    try:
        date = datetime.date(year, month, day)
    except ValueError as error:
        raise VersionError(f"{version!r} names no real date: {error}") from None
    return date, counter


def format_version(date: datetime.date, counter: int) -> str:
    return f"{date:%Y.%m.%d}.{counter}"


def released(tags: Iterable[str]) -> set[str]:
    """The versions a tag list names; a tag of another form is not one."""
    versions = set()
    for tag in tags:
        if tag.startswith("v") and _VERSION_RE.match(tag[1:]):
            versions.add(tag[1:])
    return versions


def next_version(date: datetime.date, tags: Iterable[str]) -> str:
    """The first version of the day that no tag names yet."""
    taken = released(tags)
    counter = 0
    while format_version(date, counter) in taken:
        counter += 1
    return format_version(date, counter)


def check(version: str, tags: Iterable[str]) -> None:
    """Raises VersionError unless the version is well formed and untagged."""
    date, _ = parse(version)
    if version in released(tags):
        raise VersionError(
            f"v{version} is already tagged; the next free one is "
            f"{next_version(date, tags)}"
        )


def pep440(version: str) -> str:
    """The normalized form a wheel carries: `2026.01.05.0` is `2026.1.5.0`."""
    date, counter = parse(version)
    return f"{date.year}.{date.month}.{date.day}.{counter}"


def _tags() -> list[str]:
    result = subprocess.run(
        ["git", "tag", "--list", "v*"],
        check=True,
        capture_output=True,
        text=True,
    )
    return result.stdout.split()


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python3 -m tools.release.version")
    commands = parser.add_subparsers(dest="command", required=True)
    next_parser = commands.add_parser("next", help="the next free version")
    next_parser.add_argument(
        "--date",
        type=datetime.date.fromisoformat,
        default=None,
        help="the release date, YYYY-MM-DD (default: today, in UTC)",
    )
    check_parser = commands.add_parser("check", help="a version is free")
    check_parser.add_argument("version")
    pep440_parser = commands.add_parser("pep440", help="a wheel's form of it")
    pep440_parser.add_argument("version")
    args = parser.parse_args(argv)

    try:
        if args.command == "next":
            date = args.date or datetime.datetime.now(datetime.UTC).date()
            sys.stdout.write(next_version(date, _tags()) + "\n")
        elif args.command == "check":
            check(args.version, _tags())
        else:
            sys.stdout.write(pep440(args.version) + "\n")
    except VersionError as error:
        sys.stderr.write(f"error: {error}\n")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
