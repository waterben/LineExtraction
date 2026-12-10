"""The settings a change folder carries, and what they resolve to."""

from __future__ import annotations

from pathlib import Path

import pytest

from tools.planning import change_settings, refine, task_format


def _change(tmp_path: Path, config: str) -> Path:
    folder = tmp_path / "change"
    folder.mkdir(parents=True)
    (folder / ".openspec.yaml").write_text(config, encoding="utf-8")
    return folder


def test_resolution(tmp_path: Path) -> None:
    # Each schema's default, where the change names nothing.
    for schema, loop, level in (
        ("lean", "per-wp", "unattended"),
        ("poc", "none", "unattended"),
        ("strict", "per-task", "supervised"),
        ("spec-driven", "per-task", "supervised"),
    ):
        folder = _change(tmp_path / schema, f"schema: {schema}\n")
        assert change_settings.resolve_loop(folder) == (loop, f"schema {schema}")
        assert change_settings.resolve_autonomy(folder) == (level, f"schema {schema}")

    # A change naming its own cadence and level.
    named = _change(
        tmp_path / "named", "schema: lean\nloop: batch\nautonomy: workpackage\n"
    )
    assert change_settings.resolve_loop(named) == ("batch", "change")
    assert change_settings.resolve_autonomy(named) == ("workpackage", "change")

    # A flag beats a session override, which beats the change's line.
    assert change_settings.resolve_loop(named, flag="per-task") == ("per-task", "flag")
    assert change_settings.resolve_loop(named, session="none") == ("none", "session")
    assert change_settings.resolve_loop(named, flag="per-task", session="none") == (
        "per-task",
        "flag",
    )
    assert change_settings.resolve_autonomy(named, flag="supervised") == (
        "supervised",
        "flag",
    )
    assert change_settings.resolve_autonomy(named, session="task") == (
        "task",
        "session",
    )

    # A quoted value and a trailing comment are read the same.
    quoted = _change(tmp_path / "quoted", "schema: lean\nloop: 'batch'  # why\n")
    assert change_settings.resolve_loop(quoted) == ("batch", "change")

    # No schema line reads as spec-driven.
    bare = _change(tmp_path / "bare", "name: x\n")
    assert change_settings.resolve_loop(bare) == ("per-task", "schema spec-driven")

    # A value no source accepts is rejected, even where a higher source
    # outranks it, and so is an unknown schema and a missing folder.
    with pytest.raises(ValueError, match="unknown loop strategy 'weekly'"):
        change_settings.resolve_loop(named, session="weekly")
    with pytest.raises(ValueError, match="unknown loop strategy 'weekly'"):
        change_settings.resolve_loop(named, flag="per-task", session="weekly")
    with pytest.raises(ValueError, match="unknown autonomy level 'fully-unattended'"):
        change_settings.resolve_autonomy(named, flag="fully-unattended")
    unknown = _change(tmp_path / "unknown", "schema: quick\n")
    with pytest.raises(ValueError, match="unknown schema 'quick'"):
        change_settings.resolve_loop(unknown)
    with pytest.raises(ValueError, match="no such folder"):
        change_settings.resolve_loop(tmp_path / "absent")

    # full-unattended is the fifth level; test_full_unattended covers what
    # it resolves to.
    assert "full-unattended" in change_settings.AUTONOMIES
    with pytest.raises(ValueError, match="unknown autonomy level 'nightly'"):
        change_settings.resolve_autonomy(named, flag="nightly")

    # A folder without .openspec.yaml is not a change at all, whatever a
    # flag or a session override says about it.
    plain = tmp_path / "plain"
    plain.mkdir()
    with pytest.raises(ValueError, match="no .openspec.yaml"):
        change_settings.resolve_loop(plain)
    with pytest.raises(ValueError, match="no .openspec.yaml"):
        change_settings.resolve_loop(plain, flag="batch")
    with pytest.raises(ValueError, match="no .openspec.yaml"):
        change_settings.resolve_autonomy(plain, session="task")

    # A bare `schema:` line is an error, not the default: the task-format
    # check reads the same file and reports it as an unknown schema.
    empty = _change(tmp_path / "empty", "schema:\n")
    with pytest.raises(ValueError, match="unknown schema ''"):
        change_settings.resolve_loop(empty)


def test_every_schema_has_a_default() -> None:
    # The gate and the resolver read one `schema:` line, so a schema the
    # gate accepts must have a default here.
    assert set(task_format.SCHEMAS) == set(change_settings.SCHEMA_LOOPS)
    assert set(task_format.SCHEMAS) == set(change_settings.SCHEMA_AUTONOMIES)
    assert set(task_format.SCHEMAS) == set(change_settings.SCHEMA_TESTING)
    assert set(task_format.SCHEMAS) == set(change_settings.SCHEMA_REFINES)
    assert set(change_settings.SCHEMA_LOOPS.values()) <= set(change_settings.LOOPS)
    assert set(change_settings.SCHEMA_AUTONOMIES.values()) <= set(
        change_settings.AUTONOMIES
    )


def test_cli(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    # The limit's default depends on the session, so the test fixes it:
    # without this the suite reads the session it happens to run in.
    monkeypatch.delenv("CLAUDE_CODE_REMOTE", raising=False)
    folder = _change(tmp_path / "lean", "schema: lean\n")
    # The lean change's limit: 3 from the default with the advanced-runs
    # module, 1 naming the module without it. The template carries both
    # lines, so the module's comes last and is the one it reads.
    limit = "parallel\t3\tdefault local\n"

    # Both settings, each with the source that decided it.
    assert change_settings.main(["resolve", str(folder)]) == 0
    out = capsys.readouterr().out
    assert out == (
        "loop\tper-wp\tschema lean\n"
        "autonomy\tunattended\tschema lean\n"
        "profile\t-\tnone\n"
        f"{limit}"
        "testing\ttdd\tschema lean\n"
        "refine\trecommended\tschema lean\n"
        "grants\t-\tnone\n"
        "decisions\topen\tdefault\n"
        "workflow\t-\tnone\n"
    )

    # A flag and a session override are reported as such.
    assert (
        change_settings.main(
            [
                "resolve",
                str(folder),
                "--loop=per-task",
                "--session-autonomy=task",
            ]
        )
        == 0
    )
    out = capsys.readouterr().out
    assert "loop\tper-task\tflag\n" in out
    assert "autonomy\ttask\tsession\n" in out

    # An unknown value is an error on stderr, not a resolved setting.
    assert change_settings.main(["resolve", str(folder), "--loop=weekly"]) == 2
    captured = capsys.readouterr()
    assert captured.out == ""
    assert "unknown loop strategy 'weekly'" in captured.err
    assert "per-task, per-wp, batch, none" in captured.err

    # A folder that is not a change folder is the same kind of error.
    plain = tmp_path / "plain"
    plain.mkdir()
    assert change_settings.main(["resolve", str(plain)]) == 2
    assert "not a change folder" in capsys.readouterr().err


def test_profile(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The change's `profile:` line is reported, not resolved: the
    precedence above it, and the set of names it may hold, belong to the
    step-model registry."""
    monkeypatch.delenv("CLAUDE_CODE_REMOTE", raising=False)
    # The lean change's limit, as test_cli states it; see there.
    limit = "parallel\t3\tdefault local\n"
    named = _change(tmp_path / "named", "schema: lean\nprofile: economy\n")
    assert change_settings.change_profile(named) == "economy"

    none = _change(tmp_path / "none", "schema: lean\n")
    assert change_settings.change_profile(none) is None

    # A quoted value, and a trailing comment, read the same as a bare one.
    quoted = _change(tmp_path / "quoted", 'schema: lean\nprofile: "best"  # for now\n')
    assert change_settings.change_profile(quoted) == "best"

    # The command line prints it beside the cadence and the level.
    assert change_settings.main(["resolve", str(named)]) == 0
    assert capsys.readouterr().out == (
        "loop\tper-wp\tschema lean\n"
        "autonomy\tunattended\tschema lean\n"
        "profile\teconomy\tchange\n"
        f"{limit}"
        "testing\ttdd\tschema lean\n"
        "refine\trecommended\tschema lean\n"
        "grants\t-\tnone\n"
        "decisions\topen\tdefault\n"
        "workflow\t-\tnone\n"
    )

    # A change naming none says so rather than inventing a default: the
    # registry's own default_profile is not this module's to report.
    assert change_settings.main(["resolve", str(none)]) == 0
    assert "profile\t-\tnone\n" in capsys.readouterr().out

    # A line with no value names no profile: an empty middle column is
    # not a raw value a caller could forward.
    empty = _change(tmp_path / "empty", "schema: lean\nprofile:\n")
    assert change_settings.change_profile(empty) is None
    assert change_settings.main(["resolve", str(empty)]) == 0
    assert "profile\t-\tnone\n" in capsys.readouterr().out

    # A name this module does not know is still reported: the accepted set
    # lives in the registry, and `make task-format-check` does not read it.
    odd = _change(tmp_path / "odd", "schema: lean\nprofile: swift\n")
    assert change_settings.change_profile(odd) == "swift"
    assert change_settings.main(["resolve", str(odd)]) == 0
    assert "profile\tswift\tchange\n" in capsys.readouterr().out
    assert task_format.check_change(odd) == []


def test_parallel(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The parallel limit: its precedence, its two defaults, and the cases
    that force it to 1 whatever a source gave."""
    monkeypatch.delenv("CLAUDE_CODE_REMOTE", raising=False)
    lean = _change(tmp_path / "lean", "schema: lean\n")

    # The local default, and the online one.
    assert change_settings.resolve_parallel(lean) == (3, "default local")
    monkeypatch.setenv("CLAUDE_CODE_REMOTE", "true")
    assert change_settings.resolve_parallel(lean) == (2, "default online")
    monkeypatch.setenv("CLAUDE_CODE_REMOTE", "false")
    assert change_settings.resolve_parallel(lean) == (3, "default local")

    # The change's own line, a session override and a flag, in that order.
    named = _change(tmp_path / "named", "schema: lean\nparallel: 4\n")
    assert change_settings.resolve_parallel(named) == (4, "change")
    assert change_settings.resolve_parallel(named, session="2") == (2, "session")
    assert change_settings.resolve_parallel(named, flag="1", session="2") == (1, "flag")

    # A strict change and the two strictest levels each force the limit to
    # 1, with a source naming the reason.
    strict = _change(tmp_path / "strict", "schema: strict\nparallel: 3\n")
    limit, source = change_settings.resolve_parallel(strict)
    assert limit == 1 and "schema strict" in source
    for level in ("supervised", "task"):
        limit, source = change_settings.resolve_parallel(lean, autonomy=level)
        assert limit == 1 and level in source

    # workpackage and unattended do not force it, and nor does the per-task
    # cadence: a wave reviews each task in its work package's worktree.
    assert change_settings.resolve_parallel(lean, autonomy="unattended") == (
        3,
        "default local",
    )
    per_task = _change(tmp_path / "per-task", "schema: lean\nloop: per-task\n")
    assert change_settings.resolve_parallel(per_task) == (3, "default local")

    # The command prints the limit and its source on a fourth line.
    monkeypatch.delenv("CLAUDE_CODE_REMOTE", raising=False)
    assert change_settings.main(["resolve", str(named), "--parallel=2"]) == 0
    assert "parallel\t2\tflag\n" in capsys.readouterr().out


def test_invalid_limits_fail_before_any_forcing(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """An invalid value from any source fails naming that source, online or
    not, and before any forcing, with the advanced-runs module or without it;
    the command exits 2 on one. Holds in every render."""
    monkeypatch.setenv("CLAUDE_CODE_REMOTE", "true")
    strict = _change(tmp_path / "strict", "schema: strict\nparallel: 3\n")
    for source, kwargs in (
        ("flag", {"flag": "0"}),
        ("session", {"session": "two"}),
    ):
        with pytest.raises(ValueError) as error:
            change_settings.resolve_parallel(strict, **kwargs)
        assert source in str(error.value)
    bad = _change(tmp_path / "bad", "schema: lean\nparallel: 0\n")
    with pytest.raises(ValueError) as error:
        change_settings.resolve_parallel(bad)
    assert "change" in str(error.value)

    # A line with no value is a value the change gave, badly: the format
    # check reports it, so the resolver must not read it as no line at all
    # and fall through to a default.
    empty = _change(tmp_path / "empty", "schema: lean\nparallel:\n")
    with pytest.raises(ValueError) as error:
        change_settings.resolve_parallel(empty)
    assert "change" in str(error.value)

    monkeypatch.delenv("CLAUDE_CODE_REMOTE", raising=False)
    named = _change(tmp_path / "named", "schema: lean\nparallel: 4\n")
    assert change_settings.main(["resolve", str(named), "--session-parallel=0"]) == 2
    assert "session" in capsys.readouterr().err


def test_without_the_module_the_limit_is_serial(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Without the advanced-runs module every change runs one work package at a
    time, its source naming the module, and an invalid value still fails
    naming its own source. The template keeps the module, so the test sets the
    flag the render without it sets; it holds in every render."""
    monkeypatch.setattr(change_settings, "WAVES_SHIPPED", False)
    monkeypatch.delenv("CLAUDE_CODE_REMOTE", raising=False)
    strict = _change(tmp_path / "strict", "schema: strict\nparallel: 3\n")
    lean = _change(tmp_path / "lean", "schema: lean\nparallel: 3\n")
    serial = (1, "advanced-runs left out")
    assert change_settings.resolve_parallel(strict) == serial
    assert change_settings.resolve_parallel(lean) == serial
    assert change_settings.resolve_parallel(lean, flag="2") == serial
    bad = _change(tmp_path / "bad", "schema: lean\nparallel: 0\n")
    empty = _change(tmp_path / "empty", "schema: lean\nparallel:\n")
    for folder, kwargs, source in (
        (lean, {"flag": "0"}, "flag"),
        (lean, {"session": "two"}, "session"),
        (bad, {}, "change"),
        (empty, {}, "change"),
    ):
        with pytest.raises(ValueError) as error:
            change_settings.resolve_parallel(folder, **kwargs)
        assert source in str(error.value), source


def test_full_unattended(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """The fifth level, which no schema defaults to. Online it resolves as
    itself from any source; locally only the run's flag keeps it, and any
    other source resolves to `unattended`, with the source saying why, so a
    change's line alone never pushes a developer's branch."""
    change = _change(tmp_path, "schema: lean\nautonomy: full-unattended\n")

    monkeypatch.setenv("CLAUDE_CODE_REMOTE", "true")
    assert change_settings.resolve_autonomy(change) == ("full-unattended", "change")
    assert change_settings.resolve_autonomy(change, flag="task") == ("task", "flag")

    monkeypatch.delenv("CLAUDE_CODE_REMOTE", raising=False)
    level, source = change_settings.resolve_autonomy(change)
    assert level == "unattended"
    assert source == "change -- named in the run's start for a local run"

    # The level is accepted from a flag and from the session too: the flag
    # keeps it, the session is downgraded the way the change's line is.
    monkeypatch.setenv("CLAUDE_CODE_REMOTE", "false")
    assert change_settings.resolve_autonomy(change, flag="full-unattended") == (
        "full-unattended",
        "flag",
    )
    assert change_settings.resolve_autonomy(change, session="full-unattended") == (
        "unattended",
        "session -- named in the run's start for a local run",
    )

    # No schema defaults to it.
    assert "full-unattended" not in change_settings.SCHEMA_AUTONOMIES.values()

    # A value outside the five is still an error, and the message names all
    # five.
    with pytest.raises(ValueError) as error:
        change_settings.resolve_autonomy(change, flag="sometimes")
    assert "full-unattended" in str(error.value)


# The reason a local run gives where `full-unattended` came from anything
# but the run's own flag.
LOCAL_REASON = " -- named in the run's start for a local run"


def test_full_unattended_local_from_flag(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Locally, the flag `openspec-ship` passes on its hand-off, and that a
    person's words in the turn starting the run are turned into, keeps the
    level, whatever the change's line or the session says."""
    monkeypatch.delenv("CLAUDE_CODE_REMOTE", raising=False)
    plain = _change(tmp_path / "plain", "schema: lean\n")
    assert change_settings.resolve_autonomy(plain, flag="full-unattended") == (
        "full-unattended",
        "flag",
    )
    lined = _change(tmp_path / "lined", "schema: lean\nautonomy: full-unattended\n")
    assert change_settings.resolve_autonomy(
        lined, flag="full-unattended", session="full-unattended"
    ) == ("full-unattended", "flag")
    # `false` is a local session too.
    monkeypatch.setenv("CLAUDE_CODE_REMOTE", "false")
    assert change_settings.resolve_autonomy(plain, flag="full-unattended") == (
        "full-unattended",
        "flag",
    )


def test_full_unattended_local_from_change_line(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Locally, a change's `autonomy:` line or a
    workflow's value resolves to `unattended`, the source saying why, so a
    line alone never pushes a local branch."""
    monkeypatch.delenv("CLAUDE_CODE_REMOTE", raising=False)
    change = _change(tmp_path, "schema: lean\nautonomy: full-unattended\n")
    assert change_settings.resolve_autonomy(change) == (
        "unattended",
        "change" + LOCAL_REASON,
    )
    # A workflow's value is downgraded the same way, its source kept.
    root = _repository(
        tmp_path,
        REGISTRY.replace('autonomy = "workpackage"', 'autonomy = "full-unattended"'),
    )
    flowing = _in(root, "flowing", "schema: lean\n")
    assert change_settings.resolve_autonomy(flowing) == (
        "unattended",
        "workflow team" + LOCAL_REASON,
    )


def test_full_unattended_local_from_session(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Locally, a session value resolves to `unattended`: it holds a
    statement made at any point in the session, not only in the turn that
    starts the run."""
    monkeypatch.delenv("CLAUDE_CODE_REMOTE", raising=False)
    change = _change(tmp_path, "schema: lean\n")
    assert change_settings.resolve_autonomy(change, session="full-unattended") == (
        "unattended",
        "session" + LOCAL_REASON,
    )


def test_full_unattended_online_from_any_source(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Online, the level resolves as itself whichever source names it."""
    monkeypatch.setenv("CLAUDE_CODE_REMOTE", "true")
    plain = _change(tmp_path / "plain", "schema: lean\n")
    lined = _change(tmp_path / "lined", "schema: lean\nautonomy: full-unattended\n")
    assert change_settings.resolve_autonomy(lined) == ("full-unattended", "change")
    assert change_settings.resolve_autonomy(plain, flag="full-unattended") == (
        "full-unattended",
        "flag",
    )
    assert change_settings.resolve_autonomy(plain, session="full-unattended") == (
        "full-unattended",
        "session",
    )
    root = _repository(
        tmp_path,
        REGISTRY.replace('autonomy = "workpackage"', 'autonomy = "full-unattended"'),
    )
    flowing = _in(root, "flowing", "schema: lean\n")
    assert change_settings.resolve_autonomy(flowing) == (
        "full-unattended",
        "workflow team",
    )


def test_testing_mode(tmp_path: Path) -> None:
    # Each schema's default: test-first everywhere but a proof of concept.
    for schema, mode in (
        ("lean", "tdd"),
        ("poc", "test-after"),
        ("strict", "tdd"),
        ("spec-driven", "tdd"),
    ):
        folder = _change(tmp_path / schema, f"schema: {schema}\n")
        assert change_settings.resolve_testing(folder) == (mode, f"schema {schema}")

    # The change's line, then a session override, then a flag.
    named = _change(tmp_path / "named", "schema: lean\ntesting: test-after\n")
    assert change_settings.resolve_testing(named) == ("test-after", "change")
    assert change_settings.resolve_testing(named, session="tdd") == ("tdd", "session")
    with pytest.raises(ValueError, match="unknown testing mode 'tests-first'"):
        change_settings.resolve_testing(named, flag="tests-first")


def test_refine_setting(tmp_path: Path) -> None:
    for schema, setting in (
        ("lean", "recommended"),
        ("poc", "off"),
        ("strict", "required"),
        ("spec-driven", "required"),
    ):
        folder = _change(tmp_path / schema, f"schema: {schema}\n")
        assert change_settings.resolve_refine(folder) == (setting, f"schema {schema}")

    named = _change(tmp_path / "named", "schema: lean\nrefine: required\n")
    assert change_settings.resolve_refine(named) == ("required", "change")
    assert change_settings.resolve_refine(named, flag="off") == ("off", "flag")
    with pytest.raises(ValueError, match="unknown refine setting 'always'"):
        change_settings.resolve_refine(named, session="always")


def test_grants(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    none = _change(tmp_path / "none", "schema: lean\n")
    assert change_settings.change_grants(none) is None

    granted = _change(
        tmp_path / "granted",
        "schema: lean\ngrants: [toolchain, 'recorded-contract']  # asked in refine\n",
    )
    assert change_settings.change_grants(granted) == ["toolchain", "recorded-contract"]

    empty = _change(tmp_path / "empty", "schema: lean\ngrants: []\n")
    assert change_settings.change_grants(empty) == []
    with pytest.raises(ValueError, match="listed twice"):
        change_settings.parse_grants("[toolchain, toolchain]")
    with pytest.raises(ValueError, match="an empty item"):
        change_settings.parse_grants("[toolchain,,scope]")

    # The resolver prints the grants with their source, after the other lines.
    assert change_settings.main(["resolve", str(granted)]) == 0
    out = capsys.readouterr().out
    assert "testing\ttdd\tschema lean\n" in out
    assert "refine\trecommended\tschema lean\n" in out
    assert "grants\ttoolchain,recorded-contract\tchange\n" in out
    assert change_settings.main(["resolve", str(none)]) == 0
    assert "grants\t-\tnone\n" in capsys.readouterr().out

    # An unknown class, or one that is never grantable, is an error.
    bad = _change(tmp_path / "bad", "schema: lean\ngrants: [credential]\n")
    assert change_settings.main(["resolve", str(bad)]) == 2
    assert "never grantable" in capsys.readouterr().err


REGISTRY = """\
default = "team"

[workflows.team]
description = "Task-based."
schema = "lean"
loop = "per-task"
autonomy = "workpackage"
testing = "test-after"
refine = "required"
parallel = 4

[workflows.standard]
description = "Work-package-based."
schema = "lean"
loop = "per-wp"
"""


def _repository(tmp_path: Path, registry: str | None = REGISTRY) -> Path:
    """A repository root, with the registry where one is given."""
    root = tmp_path / "repo"
    (root / ".agents").mkdir(parents=True)
    if registry is not None:
        (root / ".agents/workflow.toml").write_text(registry, encoding="utf-8")
    return root


def _in(root: Path, name: str, config: str) -> Path:
    folder = root / "openspec/changes" / name
    folder.mkdir(parents=True)
    (folder / ".openspec.yaml").write_text(config, encoding="utf-8")
    return folder


def test_named_workflow(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A change names the workflow it follows, and a run's flag names one
    over it; either beats the registry's default, and must be on the
    change's schema."""
    monkeypatch.delenv("CLAUDE_CODE_REMOTE", raising=False)
    root = _repository(tmp_path)
    planned = _in(root, "planned", "schema: lean\nworkflow: standard\n")
    assert change_settings.choose_workflow(planned) == ("standard", "change")
    assert change_settings.resolve_loop(planned) == ("per-wp", "workflow standard")
    # A setting the named workflow leaves out falls to the schema, not to
    # the default workflow's value.
    assert change_settings.resolve_autonomy(planned) == ("unattended", "schema lean")

    # The flag beats the change's line.
    assert change_settings.choose_workflow(planned, "team") == ("team", "flag")
    assert change_settings.resolve_loop(planned, workflow="team") == (
        "per-task",
        "workflow team",
    )
    # The change's own settings line still beats any workflow.
    lined = _in(root, "lined", "schema: lean\nworkflow: standard\nloop: batch\n")
    assert change_settings.resolve_loop(lined) == ("batch", "change")

    # Without a line or a flag the default applies, on its schema only.
    plain = _in(root, "plain", "schema: lean\n")
    assert change_settings.choose_workflow(plain) == ("team", "default")
    poc = _in(root, "poc", "schema: poc\nskip_specs: true\n")
    assert change_settings.choose_workflow(poc) is None

    # A named workflow on another schema, or one the registry lacks, fails
    # naming its source.
    strict = _in(root, "strict", "schema: strict\nworkflow: standard\n")
    with pytest.raises(ValueError) as error:
        change_settings.resolve_loop(strict)
    assert "change" in str(error.value) and "strict" in str(error.value)
    with pytest.raises(ValueError) as error:
        change_settings.resolve_loop(plain, workflow="kanban")
    assert "flag" in str(error.value) and "kanban" in str(error.value)
    # A flag does not hide a change's line that names no workflow.
    unknown = _in(root, "unknown", "schema: lean\nworkflow: kanban\n")
    with pytest.raises(ValueError) as error:
        change_settings.choose_workflow(unknown, "team")
    assert "change" in str(error.value) and "kanban" in str(error.value)
    # A flag on another schema says how to run the change instead.
    with pytest.raises(ValueError, match="without --workflow"):
        change_settings.choose_workflow(
            _in(root, "strict2", "schema: strict\n"), "standard"
        )
    # A change outside openspec/changes/ has no registry, and says so.
    stray = tmp_path / "stray"
    stray.mkdir()
    (stray / ".openspec.yaml").write_text("schema: lean\n", encoding="utf-8")
    with pytest.raises(ValueError, match="no workflow registry applies"):
        change_settings.choose_workflow(stray, "standard")
    # A folder that is not a change says so before any workflow is read.
    with pytest.raises(ValueError, match="no such folder"):
        change_settings.choose_workflow(root / "nope", "standard")

    # The refine gate takes the same flag: the team workflow requires
    # refine, the standard workflow leaves it to the schema's recommendation.
    assert refine.gate(planned)[0] == "warn"
    assert refine.gate(planned, workflow="team")[0] == "stop"
    assert refine.main(["gate", str(planned), "--workflow=team"]) == 1
    capsys.readouterr()

    # The command line prints the workflow last, and takes the flag.
    assert change_settings.main(["resolve", str(planned)]) == 0
    out = capsys.readouterr().out
    assert "loop\tper-wp\tworkflow standard\n" in out
    assert out.endswith("workflow\tstandard\tchange\n")
    assert change_settings.main(["resolve", str(planned), "--workflow=team"]) == 0
    out = capsys.readouterr().out
    assert "loop\tper-task\tworkflow team\n" in out
    assert out.endswith("workflow\tteam\tflag\n")
    assert change_settings.main(["resolve", str(poc)]) == 0
    assert capsys.readouterr().out.endswith("workflow\t-\tnone\n")
    assert change_settings.main(["resolve", str(strict)]) == 2
    assert "strict" in capsys.readouterr().err


TIERS = """\
default = "standard"

[workflows.fast]
description = "Proof of concept."
schema = "poc"
loop = "none"
profile = "economy"

[workflows.standard]
description = "Work-package-based."
schema = "lean"
loop = "per-wp"
profile = "guarded"

[workflows.strict]
description = "Task-based."
schema = "strict"
loop = "per-task"
autonomy = "supervised"
profile = "best"
"""


def test_old_workflow_names_resolve(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """`plan` and `poc` are aliases of `standard` and `fast` wherever a
    workflow is named, and resolve to the tier's values under the tier's
    name; `spec` is refused, naming the line that gives per-task review."""
    monkeypatch.delenv("CLAUDE_CODE_REMOTE", raising=False)
    root = _repository(tmp_path, TIERS)
    aliased = _in(root, "aliased", "schema: lean\nworkflow: plan\n")
    assert change_settings.choose_workflow(aliased) == ("standard", "change")
    assert change_settings.resolve_loop(aliased) == ("per-wp", "workflow standard")
    fast = _in(root, "fast", "schema: poc\nskip_specs: true\nworkflow: poc\n")
    assert change_settings.choose_workflow(fast) == ("fast", "change")
    assert change_settings.resolve_loop(fast) == ("none", "workflow fast")
    assert change_settings.main(["resolve", str(aliased)]) == 0
    assert capsys.readouterr().out.endswith("workflow\tstandard\tchange\n")

    # The flag accepts an alias, and beats the change's line.
    plain = _in(root, "plain", "schema: lean\n")
    assert change_settings.choose_workflow(plain, "plan") == ("standard", "flag")
    assert change_settings.main(["resolve", str(plain), "--workflow=plan"]) == 0
    assert capsys.readouterr().out.endswith("workflow\tstandard\tflag\n")

    # Where the registry has no table for the tier, the message names what
    # was written, as an alias of the tier.
    no_tier = _repository(
        tmp_path / "no-tier",
        TIERS.replace("[workflows.standard]", "[workflows.other]").replace(
            'default = "standard"', 'default = "fast"'
        ),
    )
    with pytest.raises(ValueError, match=r"'plan' \(an alias of 'standard'\)"):
        change_settings.choose_workflow(
            _in(no_tier, "old-line", "schema: lean\nworkflow: plan\n")
        )

    # A registry whose default is an alias resolves it.
    old_default = _repository(
        tmp_path / "old", TIERS.replace('default = "standard"', 'default = "plan"')
    )
    assert change_settings.choose_workflow(
        _in(old_default, "lean", "schema: lean\n")
    ) == ("standard", "default")

    # `spec` is refused from each source, naming `loop: per-task`.
    spec_line = _in(root, "spec-line", "schema: lean\nworkflow: spec\n")
    with pytest.raises(ValueError, match=r"loop: per-task"):
        change_settings.choose_workflow(spec_line)
    with pytest.raises(ValueError, match=r"loop: per-task"):
        change_settings.choose_workflow(plain, "spec")
    spec_default = _repository(
        tmp_path / "spec", TIERS.replace('default = "standard"', 'default = "spec"')
    )
    with pytest.raises(ValueError, match=r"loop: per-task"):
        change_settings.choose_workflow(_in(spec_default, "lean", "schema: lean\n"))
    assert change_settings.main(["resolve", str(spec_line)]) == 2
    assert "loop: per-task" in capsys.readouterr().err

    # The tier's profile is not a source for the resolver.
    assert change_settings.main(["resolve", str(plain)]) == 0
    out = capsys.readouterr().out
    assert "profile\t-\tnone\n" in out
    assert "guarded" not in out


def test_workflow_level(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The default workflow supplies what a change on its schema does not
    name, after the change's line and before the schema's default."""
    monkeypatch.delenv("CLAUDE_CODE_REMOTE", raising=False)
    root = _repository(tmp_path)
    lean = _in(root, "lean", "schema: lean\n")
    source = "workflow team"
    assert change_settings.resolve_loop(lean) == ("per-task", source)
    assert change_settings.resolve_autonomy(lean) == ("workpackage", source)
    assert change_settings.resolve_testing(lean) == ("test-after", source)
    assert change_settings.resolve_refine(lean) == ("required", source)
    # The workflow's limit applies, its per-task cadence notwithstanding.
    assert change_settings.resolve_parallel(lean) == (4, source)

    # The change's line, a session override and a flag still win.
    named = _in(root, "named", "schema: lean\nloop: batch\nparallel: 2\n")
    assert change_settings.resolve_loop(named) == ("batch", "change")
    assert change_settings.resolve_loop(named, session="none") == ("none", "session")
    assert change_settings.resolve_parallel(named) == (2, "change")

    # Another schema keeps its own defaults.
    poc = _in(root, "poc", "schema: poc\nskip_specs: true\n")
    assert change_settings.resolve_loop(poc) == ("none", "schema poc")
    assert change_settings.resolve_testing(poc) == ("test-after", "schema poc")

    # The registry's default decides which workflow applies.
    plan_root = _repository(
        tmp_path / "plan", REGISTRY.replace('default = "team"', 'default = "standard"')
    )
    planned = _in(plan_root, "lean", "schema: lean\n")
    assert change_settings.resolve_loop(planned) == ("per-wp", "workflow standard")
    # A setting the workflow leaves out falls through to the schema.
    assert change_settings.resolve_autonomy(planned) == ("unattended", "schema lean")

    # No registry: the level does not exist.
    bare = _in(_repository(tmp_path / "bare", None), "lean", "schema: lean\n")
    assert change_settings.resolve_loop(bare) == ("per-wp", "schema lean")
    assert change_settings.resolve_parallel(bare) == (3, "default local")

    # A workflow value is validated like any other source's.
    broken_root = _repository(
        tmp_path / "broken",
        REGISTRY.replace('autonomy = "workpackage"', 'autonomy = "sometimes"'),
    )
    broken = _in(broken_root, "lean", "schema: lean\n")
    with pytest.raises(ValueError) as error:
        change_settings.resolve_autonomy(broken)
    assert "workflow team" in str(error.value)
    bad_limit = _in(
        _repository(
            tmp_path / "limit", REGISTRY.replace("parallel = 4", "parallel = 0")
        ),
        "lean",
        "schema: lean\n",
    )
    with pytest.raises(ValueError) as error:
        change_settings.resolve_parallel(bad_limit)
    assert "workflow team" in str(error.value)

    # The command line prints the source.
    assert change_settings.main(["resolve", str(lean)]) == 0
    out = capsys.readouterr().out
    assert "loop\tper-task\tworkflow team\n" in out
    assert "testing\ttest-after\tworkflow team\n" in out


GRANTING_REGISTRY = """\
default = "team"

[workflows.team]
description = "Task-based."
schema = "lean"
loop = "per-task"
grants = ["toolchain"]

[workflows.standard]
description = "Work-package-based."
schema = "lean"
loop = "per-wp"
grants = []
"""


def test_workflow_grants(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A change's grants come from its own `grants:` line, else from the
    workflow that applies, else none. A flag or a session value adds none,
    and an empty list is a value of its own."""
    monkeypatch.delenv("CLAUDE_CODE_REMOTE", raising=False)
    root = _repository(tmp_path, GRANTING_REGISTRY)

    # A lean change with no line takes the default workflow's grants, and the
    # command line says so.
    lean = _in(root, "lean", "schema: lean\n")
    assert change_settings.main(["resolve", str(lean)]) == 0
    assert "grants\ttoolchain\tworkflow team\n" in capsys.readouterr().out
    assert change_settings.resolve_grants(lean) == (["toolchain"], "workflow team")

    # The change's own line beats the workflow, and an empty line is a value.
    scoped = _in(root, "scoped", "schema: lean\ngrants: [scope]\n")
    assert change_settings.resolve_grants(scoped) == (["scope"], "change")
    emptied = _in(root, "emptied", "schema: lean\ngrants: []\n")
    assert change_settings.resolve_grants(emptied) == ([], "change")

    # A workflow that sets an empty list grants nothing, and names its source.
    planned = _in(root, "planned", "schema: lean\nworkflow: standard\n")
    assert change_settings.resolve_grants(planned) == ([], "workflow standard")
    assert change_settings.main(["resolve", str(planned)]) == 0
    assert "grants\t-\tworkflow standard\n" in capsys.readouterr().out

    # The run's workflow flag picks the workflow, as it does for the other
    # settings; neither a grants flag nor a session value exists.
    assert change_settings.resolve_grants(lean, workflow="standard") == (
        [],
        "workflow standard",
    )
    with pytest.raises(SystemExit):
        change_settings.main(["resolve", str(lean), "--grants=scope"])
    with pytest.raises(SystemExit):
        change_settings.main(["resolve", str(lean), "--session-grants=scope"])
    capsys.readouterr()

    # A registry that sets no grants, no registry at all, and a change on
    # another schema each grant none, and the command line says so.
    bare = _in(_repository(tmp_path / "bare", REGISTRY), "lean", "schema: lean\n")
    assert change_settings.resolve_grants(bare) == (None, "none")
    absent = _in(_repository(tmp_path / "absent", None), "lean", "schema: lean\n")
    assert change_settings.resolve_grants(absent) == (None, "none")
    poc = _in(root, "poc", "schema: poc\nskip_specs: true\n")
    assert change_settings.resolve_grants(poc) == (None, "none")
    assert change_settings.main(["resolve", str(poc)]) == 0
    assert "grants\t-\tnone\n" in capsys.readouterr().out

    # A workflow's grants are validated like the line's, and the error names
    # the workflow.
    credential = _repository(
        tmp_path / "credential",
        GRANTING_REGISTRY.replace('grants = ["toolchain"]', 'grants = ["credential"]'),
    )
    with pytest.raises(ValueError, match="workflow team") as error:
        change_settings.resolve_grants(_in(credential, "lean", "schema: lean\n"))
    assert "never grantable" in str(error.value)
    not_list = _repository(
        tmp_path / "not-list",
        GRANTING_REGISTRY.replace('grants = ["toolchain"]', 'grants = "toolchain"'),
    )
    with pytest.raises(ValueError, match="workflow team") as error:
        change_settings.resolve_grants(_in(not_list, "lean", "schema: lean\n"))
    assert "list" in str(error.value)
    with pytest.raises(ValueError, match="workflow team"):
        change_settings.resolve_grants(
            _in(credential, "lined", "schema: lean\ngrants: [scope]\n")
        )
    refused = _in(credential, "refused", "schema: lean\n")
    assert change_settings.main(["resolve", str(refused)]) == 2
    assert "never grantable" in capsys.readouterr().err


def test_decisions_setting(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A change's `decisions:` line says which status its run records. The
    line is the change's own: no flag, session value or workflow sets it,
    and a change without one records `open`."""
    monkeypatch.delenv("CLAUDE_CODE_REMOTE", raising=False)
    defaulted = _change(tmp_path / "defaulted", "schema: lean\ndecisions: defaulted\n")
    assert change_settings.change_decisions(defaulted) == "defaulted"
    assert change_settings.resolve_decisions(defaulted) == ("defaulted", "change")

    # No line is `open`, from the default rather than from any schema.
    none = _change(tmp_path / "none", "schema: strict\n")
    assert change_settings.change_decisions(none) is None
    assert change_settings.resolve_decisions(none) == ("open", "default")

    # A quoted value and a trailing comment read the same as a bare one.
    quoted = _change(tmp_path / "quoted", "schema: lean\ndecisions: 'open'  # why\n")
    assert change_settings.resolve_decisions(quoted) == ("open", "change")

    # An unknown value is rejected with the values the line takes.
    maybe = _change(tmp_path / "maybe", "schema: lean\ndecisions: maybe\n")
    with pytest.raises(ValueError, match="unknown decisions setting 'maybe'") as error:
        change_settings.resolve_decisions(maybe)
    assert "open, defaulted" in str(error.value)

    # The command line prints it with its source, before the workflow.
    assert change_settings.main(["resolve", str(defaulted)]) == 0
    out = capsys.readouterr().out
    assert "decisions\tdefaulted\tchange\n" in out
    assert out.endswith("decisions\tdefaulted\tchange\nworkflow\t-\tnone\n")
    assert change_settings.main(["resolve", str(none)]) == 0
    assert "decisions\topen\tdefault\n" in capsys.readouterr().out
    assert change_settings.main(["resolve", str(maybe)]) == 2
    assert "unknown decisions setting 'maybe'" in capsys.readouterr().err

    # Neither a flag nor a session value exists for it.
    with pytest.raises(SystemExit):
        change_settings.main(["resolve", str(none), "--decisions=defaulted"])
    with pytest.raises(SystemExit):
        change_settings.main(["resolve", str(none), "--session-decisions=defaulted"])
    capsys.readouterr()
