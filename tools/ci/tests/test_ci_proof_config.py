"""The repository's own `.github/ci.toml` proof configuration, and what its
guide says about the proof: the workflow check, `ci-covers` and the
`ci:skip` section."""

from __future__ import annotations

import os
import shlex
import shutil
import subprocess
import sys
from collections.abc import Sequence
from pathlib import Path

import pytest

from tools.ci import scope, workflows

ROOT = Path(__file__).resolve().parents[3]


def test_ci_only_is_empty() -> None:
    """Every image check is a job of `ci.yml`, so no workflow beside it runs on
    a path filter of its own, and the verdict's workflow check finds nothing."""
    assert scope.load_config(ROOT / scope.SETTINGS).ci_only == ()
    assert workflows.check(ROOT) == []


def _scrubbed_env() -> dict[str, str]:
    """The environment of a make that runs pytest, less what would leak into a
    make or a git of the test's own."""
    return {
        name: value
        for name, value in os.environ.items()
        if name not in {"MAKEFLAGS", "MFLAGS", "MAKELEVEL"}
        and not name.startswith("GIT_")
    }


def _git(root: Path, *args: str) -> None:
    subprocess.run(
        ["git", "-c", "commit.gpgsign=false", *args],
        cwd=root,
        env={**_scrubbed_env(), "GIT_CONFIG_GLOBAL": os.devnull},
        check=True,
        capture_output=True,
    )


@pytest.mark.skipif(
    not (ROOT / "Makefile").exists(),
    reason="no Makefile: the mapped ci-covers is the module's own exit status",
)
def test_make_ci_covers_passes_the_verdict_on(tmp_path: Path) -> None:
    """`make -s ci-covers` runs the module for real, in a repository that has a
    base and no record, so the verdict is not safe: the target exits non-zero
    (make reports a failing recipe as 2, whatever the module's code) and
    prints the module's lines."""
    repo = tmp_path / "repo"
    (repo / ".agents").mkdir(parents=True)
    (repo / ".github").mkdir()
    for name in (".agents/project.toml", ".github/ci.toml"):
        shutil.copy(ROOT / name, repo / name)
    for command in (
        ["init", "--quiet"],
        ["config", "user.name", "Test"],
        ["config", "user.email", "test@example.org"],
        ["add", ".agents", ".github"],
        ["commit", "--quiet", "-m", "Start"],
        ["update-ref", "refs/remotes/origin/main", "HEAD"],
    ):
        _git(repo, *command)
    # Stands in for `uv run python ...`: runs the interpreter that runs this
    # test on the module, which the repository under test does not carry.
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    uv = bin_dir / "uv"
    uv.write_text(f'#!/bin/sh\nshift 2\nexec {shlex.quote(sys.executable)} "$@"\n')
    uv.chmod(0o755)
    env = {
        **_scrubbed_env(),
        "PYTHONPATH": str(ROOT),
        "PATH": f"{bin_dir}{os.pathsep}{os.environ['PATH']}",
    }

    done = subprocess.run(
        [sys.executable, "-m", "tools.ci.targets", "run", "ci-covers"],
        cwd=repo,
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )

    assert done.returncode != 0, done.stdout + done.stderr
    lines = [line for line in done.stdout.splitlines() if line.startswith("covers:")]
    assert lines[0] == "covers: ci:skip is not safe:", done.stdout + done.stderr
    assert len(lines) > 1


def _skip_section(guide: str) -> str:
    """The guide's section on when `ci:skip` is safe, up to the next `## `."""
    heading = "## When `ci:skip` is safe"
    start = guide.index(heading)
    end = guide.find("\n## ", start + len(heading))
    return guide[start : end if end != -1 else len(guide)]


def _bullets(section: str) -> list[str]:
    """Each top-level bullet of the section, its indented continuation lines
    joined to it."""
    bullets: list[str] = []
    open_bullet = False
    for line in section.splitlines():
        if line.startswith("- "):
            bullets.append(line.removeprefix("- "))
            open_bullet = True
        elif open_bullet and line.startswith("  ") and line.strip():
            bullets[-1] += " " + line.strip()
        else:
            open_bullet = False
    return bullets


def _unnamed(section: str, running: str, skipped: list[str]) -> list[str]:
    """What the section leaves out: the workflow that still runs, unless a
    bullet begins with it and says it runs, and each skipped workflow, unless a
    bullet begins with it and says it is skipped."""
    bullets = _bullets(section)

    def named(name: str, word: str) -> bool:
        return any(b.startswith(f"`{name}`") and word in b for b in bullets)

    return [
        name
        for name, word in [(running, "runs"), *((n, "skipped") for n in skipped)]
        if not named(name, word)
    ]


def _uncovered(section: str, jobs: Sequence[str]) -> list[str]:
    """Each `ci.yml` job the section leaves out: unless one bullet names it in
    code and says a proof covers it."""
    bullets = _bullets(section)
    return [
        job
        for job in jobs
        if not any(
            f"`{job}`" in b
            and "`ci.yml`" in b
            and "a proof covers" in b
            and "no proof cover" not in b
            for b in bullets
        )
    ]


def test_guide_names_what_ci_skip_leaves_running() -> None:
    guide = (ROOT / "docs" / "development" / "ci.md").read_text(encoding="utf-8")
    skipped = scope.load_config(ROOT / scope.SETTINGS).ci_only
    names = [Path(path).name for path in skipped]
    section = _skip_section(guide)

    assert _unnamed(section, "security.yml", names) == []
    # The full-run workflows of the C++ stack: a ci:skip pull request skips
    # the sanitizers as it skips coverage, and the guide says so.
    # The sanitizers workflow exists only where the C++ stack is present.
    if (ROOT / ".github" / "workflows" / "sanitizers.yml").exists():
        assert _unnamed(section, "security.yml", ["sanitizers.yml"]) == []
    # The image checks are `ci.yml` jobs a proof covers, not workflows of their
    # own. The `images` job exists only where the containers module is present.
    jobs = scope.load_config(ROOT / scope.SETTINGS).jobs
    image_jobs = [name for name in ("images", "dev-image") if name in jobs]
    assert "dev-image" in image_jobs
    assert _uncovered(section, image_jobs) == []
    assert _uncovered("- `images` is skipped", ["images"]) == ["images"]
    assert _uncovered(
        "- The `images` job of `ci.yml` is skipped, and no proof covers it",
        ["images"],
    ) == ["images"]
    assert (
        _uncovered(
            "- `ci.yml` jobs `images` and `dev-image`: a proof covers them", ["images"]
        )
        == []
    )
    assert _uncovered("- `ci.yml` job `dev-image`: a proof covers it", ["images"]) == [
        "images"
    ]
    # The check catches a section that leaves a workflow out, and one that
    # names a workflow without saying it is skipped. The repository lists no
    # workflow, so a synthetic one stands in.
    first = "example.yml"
    assert _unnamed(section, "security.yml", [first]) == [first]
    assert _unnamed(f"- `{first}` skipped", "security.yml", [first]) == ["security.yml"]
    assert _unnamed(f"- `{first}` runs", "security.yml", [first]) == [
        "security.yml",
        first,
    ]
