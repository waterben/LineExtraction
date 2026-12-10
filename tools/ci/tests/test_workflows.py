"""The workflow reader and its check against the `[ci_only]` table."""

from __future__ import annotations

from pathlib import Path

import pytest

from tools.ci import workflows

SKIP = "!contains(github.event.pull_request.labels.*.name, 'ci:skip')"

FILTERED = f"""---
name: Filtered
"on":
  pull_request:
    types: [opened, synchronize]
    paths:
      # a comment between items
      - "pr/**"
      - 'quoted.txt'

      - plain.txt  # trailing comment
  push:
    branches: [main]
    paths:
      - "push/**"
jobs:
  build:
    if: github.event_name != 'pull_request' || {SKIP}
    runs-on: @RUNS_ON@
"""

UNGUARDED = """---
name: Unguarded
"on":
  pull_request:
    paths:
      - "pr/**"
jobs:
  build:
    runs-on: @RUNS_ON@
"""

UNFILTERED = f"""---
name: Unfiltered
on:
  pull_request:
    types: [opened]
  push:
    paths:
      - "push/**"
jobs:
  build:
    if: github.event_name != 'pull_request' || {SKIP}
    runs-on: @RUNS_ON@
"""


def _write(root: Path, name: str, text: str) -> None:
    folder = root / ".github" / "workflows"
    folder.mkdir(parents=True, exist_ok=True)
    # @RUNS_ON@ stands for the one runner expression the check accepts, which
    # is spelled with `${{`, awkward inside an f-string.
    text = text.replace("@RUNS_ON@", workflows.RUNS_ON)
    (folder / name).write_text(text, encoding="utf-8")


def _config(root: Path, text: str) -> None:
    (root / ".github" / "ci.toml").write_text(text, encoding="utf-8")


def test_pull_request_paths(tmp_path: Path) -> None:
    _write(tmp_path, "filtered.yml", FILTERED)
    _write(tmp_path, "unfiltered.yml", UNFILTERED)
    folder = tmp_path / ".github" / "workflows"
    # Only pull_request's list, quotes and comments removed, push's left out.
    assert workflows.pull_request_paths(folder / "filtered.yml") == (
        "pr/**",
        "quoted.txt",
        "plain.txt",
    )
    # No pull_request paths filter: none, even though push has one.
    assert workflows.pull_request_paths(folder / "unfiltered.yml") is None
    assert workflows.skips_ci_skip(folder / "filtered.yml")
    assert workflows.skips_ci_skip(folder / "unfiltered.yml")
    _write(tmp_path, "unguarded.yml", UNGUARDED)
    assert not workflows.skips_ci_skip(folder / "unguarded.yml")


def test_unlisted_workflow_is_reported(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    _write(tmp_path, "filtered.yml", FILTERED)
    _write(tmp_path, "unguarded.yml", UNGUARDED)
    _write(tmp_path, "unfiltered.yml", UNFILTERED)
    # No [ci_only] table at all: a missing table never means nothing is CI-only.
    _config(tmp_path, "")
    assert workflows.main(["check", "--root", str(tmp_path)]) == 1
    err = capsys.readouterr().err
    assert ".github/workflows/filtered.yml" in err
    assert "[ci_only]" in err
    assert ".github/ci.toml" in err
    assert "unguarded.yml" not in err
    assert "unfiltered.yml" not in err
    # Listed, it is clean.
    _config(tmp_path, '[ci_only]\nworkflows = [".github/workflows/filtered.yml"]\n')
    assert workflows.main(["check", "--root", str(tmp_path)]) == 0
    assert capsys.readouterr().err == ""


def test_missing_listed_workflow_is_reported(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    _write(tmp_path, "unguarded.yml", UNGUARDED)
    _config(tmp_path, '[ci_only]\nworkflows = [".github/workflows/gone.yml"]\n')
    assert workflows.main(["check", "--root", str(tmp_path)]) == 1
    err = capsys.readouterr().err
    assert ".github/workflows/gone.yml" in err
    assert "does not exist" in err
    # A malformed configuration and an unusable root are exit 2.
    _config(tmp_path, "[ci_only]\nworkflow = []\n")
    assert workflows.main(["check", "--root", str(tmp_path)]) == 2
    assert workflows.main(["check", "--root", str(tmp_path / "nowhere")]) == 2


def _workflow(root: Path, name: str, event: str, job: str = "") -> Path:
    """A workflow whose `pull_request` event body is `event` (already indented)."""
    text = (
        f'---\nname: Synthetic\n"on":\n  pull_request:\n{event}\n'
        f"jobs:\n  build:\n{job or '    runs-on: @RUNS_ON@'}\n"
    )
    _write(root, name, text)
    return root / ".github" / "workflows" / name


def test_same_indent_block_list_is_read(tmp_path: Path) -> None:
    path = _workflow(
        tmp_path,
        "same.yml",
        '    paths:\n    - "a/**"\n    # between\n    - "b/[ab]*.txt"\n    types: [opened]',
    )
    assert workflows.pull_request_paths(path) == ("a/**", "b/[ab]*.txt")
    flow = _workflow(tmp_path, "flow.yml", "    paths: [\"a/[ab]*\", 'b,c']  # note")
    assert workflows.pull_request_paths(flow) == ("a/[ab]*", "b,c")


@pytest.mark.parametrize(
    "event",
    [
        '    paths-ignore:\n      - "docs/**"',
        '  pull_request: {paths: ["a/**"]}',
        '    paths: [\n      "a/**",\n      "b/**",\n    ]',
        "    paths: [a/[ab]*]",
        "    paths: []",
        "    paths:\n    types: [opened]",
        '    paths: "a/**"',
    ],
)
def test_unreadable_filter_raises(tmp_path: Path, event: str) -> None:
    if event.startswith("  pull_request:"):
        text = f'---\n"on":\n{event}\njobs: {{}}\n'
        _write(tmp_path, "w.yml", text)
        path = tmp_path / ".github" / "workflows" / "w.yml"
    else:
        path = _workflow(tmp_path, "w.yml", event)
    with pytest.raises(workflows.WorkflowError, match="w.yml"):
        workflows.pull_request_paths(path)


def test_flow_on_raises(tmp_path: Path) -> None:
    _write(tmp_path, "w.yml", '---\n"on": {pull_request: {paths: ["a/**"]}}\n')
    with pytest.raises(workflows.WorkflowError, match="w.yml"):
        workflows.pull_request_paths(tmp_path / ".github" / "workflows" / "w.yml")


def test_folded_guard_is_counted(tmp_path: Path) -> None:
    folded = (
        "    if: >-\n      github.event_name != 'pull_request'\n"
        f"      || {SKIP}\n    runs-on: @RUNS_ON@"
    )
    path = _workflow(tmp_path, "w.yml", '    paths:\n      - "a/**"', folded)
    assert workflows.skips_ci_skip(path)


def test_check_reports_an_unreadable_workflow(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    guard = f"    if: {SKIP}\n    runs-on: @RUNS_ON@"
    _workflow(tmp_path, "bad.yml", '    paths-ignore:\n      - "docs/**"', guard)
    # Unreadable but with no ci:skip guard: nothing to decide, nothing reported.
    _workflow(tmp_path, "harmless.yml", '    paths-ignore:\n      - "docs/**"')
    _config(tmp_path, '[ci_only]\nworkflows = ["x"]\n')
    (tmp_path / "x").write_text("", encoding="utf-8")
    assert workflows.main(["check", "--root", str(tmp_path)]) == 1
    err = capsys.readouterr().err
    assert "bad.yml" in err
    assert "harmless.yml" not in err


def test_yaml_extension_is_read(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    guard = f"    if: {SKIP}\n    runs-on: @RUNS_ON@"
    _workflow(tmp_path, "b.yaml", '    paths:\n      - "a/**"', guard)
    _config(tmp_path, "")
    assert workflows.main(["check", "--root", str(tmp_path)]) == 1
    assert ".github/workflows/b.yaml" in capsys.readouterr().err


def test_empty_table_note(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    _write(tmp_path, "filtered.yml", FILTERED)
    _config(tmp_path, "[ci_only]\nworkflows = []\n")
    assert workflows.main(["check", "--root", str(tmp_path)]) == 1
    assert "missing or empty" in capsys.readouterr().err


def test_non_utf8_workflow_exits_2(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    _write(tmp_path, "ok.yml", UNGUARDED)
    (tmp_path / ".github" / "workflows" / "bad.yml").write_bytes(b"on: \xff\xfe\n")
    _config(tmp_path, "")
    assert workflows.main(["check", "--root", str(tmp_path)]) == 2
    assert "workflows:" in capsys.readouterr().err


def _jobs(root: Path, body: str) -> Path:
    _write(root, "jobs.yml", f'---\nname: Jobs\n"on":\n  push: {{}}\njobs:\n{body}')
    return root / ".github" / "workflows" / "jobs.yml"


def test_the_runner_expression_passes(tmp_path: Path) -> None:
    path = _jobs(
        tmp_path, "  build:\n    runs-on: @RUNS_ON@\n  test:\n    runs-on: @RUNS_ON@\n"
    )
    assert workflows.runner_problems(path) == []


def test_a_job_without_a_runner_passes(tmp_path: Path) -> None:
    path = _jobs(tmp_path, "  call:\n    uses: ./.github/workflows/other.yml\n")
    assert workflows.runner_problems(path) == []


@pytest.mark.parametrize(
    "runner",
    [
        "ubuntu-24.04",
        "${{ fromJSON(vars.LINUX_RUNS_ON || '\"ubuntu-24.04\"') }}",
        "${{ matrix.os }}",
    ],
)
def test_any_other_runner_is_reported(tmp_path: Path, runner: str) -> None:
    path = _jobs(
        tmp_path, f"  ok:\n    runs-on: @RUNS_ON@\n  build:\n    runs-on: {runner}\n"
    )
    problems = workflows.runner_problems(path)
    assert len(problems) == 1
    assert "job build" in problems[0]


def test_a_hosted_job_the_label_skips_passes(tmp_path: Path) -> None:
    guard = (
        "    if: >-\n"
        "      !contains(github.event.pull_request.labels.*.name, 'ci:self-hosted')\n"
        "    runs-on: windows-latest\n"
    )
    assert workflows.runner_problems(_jobs(tmp_path, f"  windows:\n{guard}")) == []


def test_a_commented_label_does_not_count(tmp_path: Path) -> None:
    guard = "    # 'ci:self-hosted'\n    runs-on: windows-latest\n"
    assert len(workflows.runner_problems(_jobs(tmp_path, f"  windows:\n{guard}"))) == 1


def test_check_reports_a_runner(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    _jobs(tmp_path, "  build:\n    runs-on: ubuntu-24.04\n")
    _config(tmp_path, "")
    assert workflows.main(["check", "--root", str(tmp_path)]) == 1
    assert "job build" in capsys.readouterr().err


def test_the_repository_workflows_use_the_runner_expression() -> None:
    root = Path(__file__).resolve().parents[3]
    folder = root / workflows.WORKFLOWS
    found = [
        problem
        for path in sorted(folder.glob("*.yml"))
        for problem in workflows.runner_problems(path)
    ]
    assert found == []
