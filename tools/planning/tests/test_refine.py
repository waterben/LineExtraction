"""The refine step's record and the gate it puts before a run."""

from __future__ import annotations

from pathlib import Path

import pytest

from tools.planning import refine, task_format


def _change(tmp_path: Path, config: str, record: str | None = None) -> Path:
    folder = tmp_path / "change"
    folder.mkdir(parents=True)
    (folder / ".openspec.yaml").write_text(config, encoding="utf-8")
    if record is not None:
        (folder / refine.FILENAME).write_text(record, encoding="utf-8")
    return folder


RECORD = """# Refine

## 2026-10-18 -- readiness

Verdict: not ready -- 2.1's test fails for another reason

## 2026-10-19 -- readiness

Verdict: ready: workpackage -- WP-003 needs a person at its boundary
"""


def test_latest_verdict_and_check() -> None:
    # The later verdict wins: refine runs again after a change is fixed.
    assert refine.latest_verdict(RECORD) == (
        "ready: workpackage",
        "WP-003 needs a person at its boundary",
    )
    assert refine.latest_verdict("# Refine\n") is None
    assert refine.latest_verdict("Verdict: ready: unattended\n") == (
        "ready: unattended",
        "",
    )
    assert refine.check(RECORD) == []

    # A verdict line that names no verdict is reported, and not read.
    bad = RECORD + "\nVerdict: mostly ready\n"
    assert refine.check(bad) == [
        (11, "a Verdict: line takes ready: unattended, ready: workpackage or not ready")
    ]
    assert refine.latest_verdict(bad) == (
        "ready: workpackage",
        "WP-003 needs a person at its boundary",
    )
    # A line that tries to be a verdict behind markup is reported too, so
    # the gate does not silently read it as no verdict.
    assert refine.check("- **Verdict:** ready: unattended\n") == [
        (1, "a Verdict: line takes ready: unattended, ready: workpackage or not ready")
    ]
    assert refine.latest_verdict("- **Verdict:** ready: unattended\n") is None
    # A `not ready` verdict must say why.
    assert refine.check("Verdict: not ready\n") == [
        (1, "a not ready verdict names its reasons after ' -- '")
    ]


@pytest.fixture(autouse=True)
def _local(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.delenv("CLAUDE_CODE_REMOTE", raising=False)


def test_gate(tmp_path: Path) -> None:
    # Required refine and no record stops an unattended run.
    strict = _change(tmp_path / "s", "schema: strict\nautonomy: unattended\n")
    status, reason = refine.gate(strict)
    assert status == "stop" and "required" in reason

    # At a level that stops after every task, a person sees every task.
    assert refine.gate(strict, autonomy="task")[0] == "go"

    # Recommended refine and no record warns.
    lean = _change(tmp_path / "l", "schema: lean\n")
    assert refine.gate(lean)[0] == "warn"

    # Off never gates.
    poc = _change(tmp_path / "p", "schema: poc\n")
    assert refine.gate(poc) == ("go", "refine off (schema poc)")

    # A verdict below the run's level warns, and goes at its own level.
    below = _change(tmp_path / "b", "schema: lean\n", RECORD)
    assert refine.gate(below)[0] == "warn"
    assert refine.gate(below, autonomy="workpackage")[0] == "go"
    required = _change(tmp_path / "r", "schema: lean\nrefine: required\n", RECORD)
    assert refine.gate(required)[0] == "stop"

    # A verdict that allows the level goes.
    ready = _change(tmp_path / "ok", "schema: lean\n", "Verdict: ready: unattended\n")
    assert refine.gate(ready) == ("go", "verdict ready: unattended")

    # A verdict line that does not parse says so, rather than "no verdict".
    garbled = _change(tmp_path / "g", "schema: lean\n", "Verdict: ready\n")
    status, reason = refine.gate(garbled)
    assert status == "warn" and "refine check" in reason


def test_cli(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    strict = _change(tmp_path / "s", "schema: strict\nautonomy: unattended\n")
    assert refine.main(["gate", str(strict)]) == 1
    out = capsys.readouterr().out
    assert out.startswith("refine\tstop\t")

    unrefined = _change(tmp_path / "u", "schema: lean\n")
    assert refine.main(["gate", str(unrefined)]) == 0
    assert capsys.readouterr().out.startswith("refine\twarn\t")
    assert refine.main(["gate", str(unrefined), "--session-refine=off"]) == 0
    assert capsys.readouterr().out.startswith("refine\tgo\t")

    lean = _change(tmp_path / "l", "schema: lean\n", RECORD)
    assert refine.main(["gate", str(lean), "--autonomy=workpackage"]) == 0
    assert capsys.readouterr().out.startswith("refine\tgo\t")
    assert refine.main(["verdict", str(lean)]) == 0
    assert capsys.readouterr().out == (
        "verdict\tready: workpackage\tWP-003 needs a person at its boundary\n"
    )
    assert refine.main(["check", str(lean)]) == 0

    none = _change(tmp_path / "n", "schema: lean\n")
    assert refine.main(["verdict", str(none)]) == 0
    assert capsys.readouterr().out == "verdict\t-\tnone\n"

    # An unknown setting is a usage error, as the settings resolver reports it.
    bad = _change(tmp_path / "x", "schema: lean\nrefine: always\n")
    assert refine.main(["gate", str(bad)]) == 2
    assert "unknown refine setting 'always'" in capsys.readouterr().err


def test_task_format_reports_a_bad_verdict(tmp_path: Path) -> None:
    folder = _change(tmp_path, "schema: lean\n", "Verdict: almost\n")
    (folder / "tasks.md").write_text("# Tasks\n", encoding="utf-8")
    findings = [f for f in task_format.check_change(folder) if "refine.md" in f.file]
    assert [(f.line, f.message) for f in findings] == [
        (1, "a Verdict: line takes ready: unattended, ready: workpackage or not ready")
    ]
