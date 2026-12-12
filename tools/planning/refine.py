"""The refine step's record, and the gate it puts before a run.

`openspec-refine` reviews a change before it runs and records what it did
in the change's `refine.md`, ending each pass with a verdict line:

    Verdict: ready: unattended
    Verdict: ready: workpackage -- WP-003 needs a person at its boundary
    Verdict: not ready -- 2.1's test fails for another reason

The latest such line is the change's verdict: refine runs again after the
change is fixed, and appends rather than rewrites. A `not ready` verdict
names its reasons after ` -- `; a ready one may.

`gate` decides whether `openspec-apply` starts, from the change's `refine:`
setting, the level the run resolves to and the verdict:

- `go` under `refine: off`; at `supervised` and `task`, where a person
  sees every task; and where the verdict allows the level --
  `ready: unattended` allows every level, `ready: workpackage` up to
  `workpackage`, `not ready` none above `task`;
- otherwise `stop` under `required` and `warn` under `recommended`.

    uv run python -m tools.planning.refine gate <folder> \\
        [--autonomy=<level>] [--session-autonomy=<level>] \\
        [--refine=<setting>] [--session-refine=<setting>] \\
        [--workflow=<name>]
    uv run python -m tools.planning.refine verdict <folder>
    uv run python -m tools.planning.refine check <folder>

`gate` prints `refine\\t<go|warn|stop>\\t<reason>` and exits 1 on `stop`;
`verdict` prints `verdict\\t<verdict>\\t<reasons>`, or `verdict\\t-\\tnone`;
`check` prints `refine.md:<line>: <message>` per malformed verdict line
and exits 1 on any. An unknown setting or level, or a folder that is not a
change, exits 2.
"""

from __future__ import annotations

import argparse
import re
import sys
from collections.abc import Sequence
from pathlib import Path

from tools.planning import change_settings

FILENAME = "refine.md"
VERDICTS = ("ready: unattended", "ready: workpackage", "not ready")

# The levels each verdict lets a run start at without a person first.
_ALLOWS = {
    "ready: unattended": (
        "supervised",
        "task",
        "workpackage",
        "unattended",
        "full-unattended",
    ),
    "ready: workpackage": ("supervised", "task", "workpackage"),
    "not ready": ("supervised", "task"),
}
# The levels at which a person sees every task, so no verdict is needed.
_WATCHED = ("supervised", "task")

# Anything that tries to be a verdict line -- behind a bullet, emphasis or
# indentation -- so `check` reports it rather than the gate missing it.
_LINE_RE = re.compile(r"^[\s*_>`-]*Verdict\b")
_VERDICT_RE = re.compile(
    r"^Verdict: (ready: unattended|ready: workpackage|not ready)(?: -- (\S.*))?\s*$"
)


def check(text: str) -> list[tuple[int, str]]:
    """Every malformed `Verdict:` line, with its line number."""
    findings: list[tuple[int, str]] = []
    for lineno, line in enumerate(text.splitlines(), 1):
        if not _LINE_RE.match(line):
            continue
        match = _VERDICT_RE.match(line)
        if not match:
            findings.append(
                (
                    lineno,
                    "a Verdict: line takes ready: unattended, ready: workpackage "
                    "or not ready",
                )
            )
        elif match.group(1) == "not ready" and not match.group(2):
            findings.append(
                (lineno, "a not ready verdict names its reasons after ' -- '")
            )
    return findings


def latest_verdict(text: str) -> tuple[str, str] | None:
    """The last well-formed verdict and its reasons, or None."""
    found = None
    for line in text.splitlines():
        match = _VERDICT_RE.match(line)
        if match:
            found = (match.group(1), match.group(2) or "")
    return found


def _record(folder: Path) -> str | None:
    path = folder / FILENAME
    return path.read_text(encoding="utf-8") if path.is_file() else None


def gate(
    folder: Path,
    autonomy: str | None = None,
    session_autonomy: str | None = None,
    setting: str | None = None,
    session_setting: str | None = None,
    workflow: str | None = None,
) -> tuple[str, str]:
    """`go`, `warn` or `stop`, and the reason; `workflow` is the run's
    `--workflow` flag. Raises ValueError for an unknown setting, level or
    workflow, or a folder that is not a change."""
    level, _ = change_settings.resolve_autonomy(
        folder, autonomy, session_autonomy, workflow
    )
    refine, source = change_settings.resolve_refine(
        folder, setting, session_setting, workflow
    )
    if refine == "off":
        return "go", f"refine off ({source})"
    if level in _WATCHED:
        return "go", f"a person sees every task at {level}"
    record = _record(folder)
    verdict = latest_verdict(record) if record is not None else None
    if verdict is not None and level in _ALLOWS[verdict[0]]:
        return "go", f"verdict {verdict[0]}"
    if verdict is None and record is not None and "Verdict:" in record:
        why = (
            f"refine.md has no well-formed verdict line for a run at {level}; "
            "run `refine check` on it"
        )
    elif verdict is None:
        why = f"no refine verdict for a run at {level}"
    else:
        why = f"verdict {verdict[0]} does not allow a run at {level}"
        if verdict[1]:
            why += f" ({verdict[1]})"
    status = "stop" if refine == "required" else "warn"
    return status, f"{why}; refine {refine} ({source})"


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="refine", description="Read a change's refine verdict and gate its run."
    )
    parser.add_argument("command", choices=["gate", "verdict", "check"])
    parser.add_argument("folder", type=Path, help="the change folder")
    parser.add_argument("--autonomy", help="the level this invocation names")
    parser.add_argument("--session-autonomy", help="the level stated in the session")
    parser.add_argument("--refine", help="the refine setting this invocation names")
    parser.add_argument("--session-refine", help="the setting stated in the session")
    parser.add_argument("--workflow", help="the workflow this invocation names")
    args = parser.parse_args(argv)
    if args.command == "gate":
        try:
            status, reason = gate(
                args.folder,
                args.autonomy,
                args.session_autonomy,
                args.refine,
                args.session_refine,
                args.workflow,
            )
        except ValueError as error:
            print(error, file=sys.stderr)
            return 2
        print(f"refine\t{status}\t{reason}")
        return 1 if status == "stop" else 0
    if not (args.folder / change_settings.CONFIG).is_file():
        print(
            f"no {change_settings.CONFIG} in {args.folder}: not a change folder",
            file=sys.stderr,
        )
        return 2
    record = _record(args.folder) or ""
    if args.command == "verdict":
        verdict = latest_verdict(record)
        if verdict is None:
            print("verdict\t-\tnone")
        else:
            print(f"verdict\t{verdict[0]}\t{verdict[1]}")
        return 0
    findings = check(record)
    for lineno, message in findings:
        print(f"{FILENAME}:{lineno}: {message}")
    return 1 if findings else 0


if __name__ == "__main__":
    sys.exit(main())
