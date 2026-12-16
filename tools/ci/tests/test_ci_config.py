"""The repository's own `.github/ci.toml`: it loads, and every slow job runs
only targets `.agents/project.toml` maps, since this repository keeps no
Makefile and runs its gate with `runner = "commands"`."""

from __future__ import annotations

import os
import subprocess
import tomllib
from datetime import UTC, datetime, timedelta
from pathlib import Path

import pytest

from tools.ci import proof, scope
from tools.ci.proof import Proof

ROOT = Path(__file__).resolve().parents[3]

# What a generated repository carries and the template does not: the record of
# the modules it was generated with.
ANSWERS = ROOT / ".agents/selection.toml"


def _phony_targets() -> set[str]:
    """Every target the Makefile declares `.PHONY`, from its database, or,
    in a repository without a Makefile, every target its overlay maps.

    A plain `make -n <name>` would also accept a file or directory the tree has,
    such as `docs`, which no rule makes."""
    if not (ROOT / "Makefile").exists():
        overlay = tomllib.loads(
            (ROOT / ".agents/project.toml").read_text(encoding="utf-8")
        )
        return set(overlay.get("commands", {}).get("make", {}))
    # Scrubbed of what a make that runs pytest exports, so the test holds there.
    scrubbed = {
        name: value
        for name, value in os.environ.items()
        if name not in {"MAKEFLAGS", "MFLAGS", "MAKELEVEL"}
    }
    # -q exits nonzero whenever a target is out of date, so only stdout counts.
    database = subprocess.run(
        ["make", "-pRrq", "--no-print-directory", "-f", "Makefile"],
        cwd=ROOT,
        env=scrubbed,
        capture_output=True,
        text=True,
        check=False,
    ).stdout
    return {
        word
        for line in database.splitlines()
        if line.startswith(".PHONY:")
        for word in line.split(":", 1)[1].split()
    }


def test_every_job_target_is_a_make_target() -> None:
    jobs = scope.load_config(ROOT / scope.SETTINGS).jobs
    # The template carries every module, so its table names a job. A generated
    # repository may name none, and passes on nothing; the lint contract holds
    # one with the web stack to its e2e job.
    assert jobs or ANSWERS.exists(), "the job table names no job"
    phony = _phony_targets()
    assert phony, "the repository declares no target"
    missing = [
        f"[jobs.{job.name}] runs {target!r}, which this repository does not have"
        " as a target"
        for job in jobs.values()
        for target in job.targets
        if target not in phony
    ]
    assert missing == []


def test_both_image_jobs_plan_for_a_dev_dockerfile_change() -> None:
    """A ready pull request changing the dev image's Dockerfile, with no label,
    plans both image jobs, since the production images' paths take in all of
    containers/; a proof of all three image targets skips both."""
    jobs = scope.load_config(ROOT / scope.SETTINGS).jobs
    payload: dict[str, object] = {"pull_request": {"draft": False, "labels": []}}
    changed = ["containers/dev.Dockerfile"]
    expected: dict[str, tuple[str, ...]] = {"dev-image": ("dev-image-check",)}
    if "images" in jobs or not ANSWERS.exists():
        expected["images"] = ("images-smoke", "images-scan")
    planned = scope.plan_jobs("pull_request", payload, changed, jobs)
    assert {name: planned.get(name) for name in expected} == expected
    proof = Proof("a" * 40, ("images-smoke", "images-scan", "dev-image-check"))
    proven = scope.plan_jobs("pull_request", payload, changed, jobs, proof=proof)
    assert {name: proven.get(name) for name in expected} == dict.fromkeys(expected, ())


def test_image_jobs_plan_for_a_dockerfile_change() -> None:
    """A ready pull request changing the production Dockerfile, with no label,
    plans the production images' targets and not the dev image's, which is
    built from other files; a proof of both image targets skips the job."""
    jobs = scope.load_config(ROOT / scope.SETTINGS).jobs
    payload: dict[str, object] = {"pull_request": {"draft": False, "labels": []}}
    changed = ["containers/app.Dockerfile"]
    # The dev image is core, so every repository has it; the production images
    # belong to the containers module, which a generated repository may lack.
    expected: dict[str, tuple[str, ...]] = {"dev-image": ()}
    if "images" in jobs or not ANSWERS.exists():
        expected["images"] = ("images-smoke", "images-scan")
    planned = scope.plan_jobs("pull_request", payload, changed, jobs)
    assert {name: planned.get(name) for name in expected} == expected
    proof = Proof("a" * 40, ("images-smoke", "images-scan"))
    proven = scope.plan_jobs("pull_request", payload, changed, jobs, proof=proof)
    assert {name: proven.get(name) for name in expected} == dict.fromkeys(expected, ())


@pytest.mark.parametrize(
    "changed",
    [
        "containers/dev.Dockerfile",
        "containers/packages/toolchain.env",
        "containers/packages/ubuntu-cpp.txt",
        "tools/dev/install-tools.sh",
        "tools/dev/doctor.sh",
        ".devcontainer/devcontainer.json",
        ".dockerignore",
    ],
)
def test_the_dev_image_job_plans_for_each_of_its_inputs(changed: str) -> None:
    """A ready pull request changing a file the dev image is built from plans
    the dev image check, and a proof of it skips the job."""
    jobs = scope.load_config(ROOT / scope.SETTINGS).jobs
    payload: dict[str, object] = {"pull_request": {"draft": False, "labels": []}}
    planned = scope.plan_jobs("pull_request", payload, [changed], jobs)
    assert planned.get("dev-image") == ("dev-image-check",)
    proof = Proof("a" * 40, ("dev-image-check",))
    proven = scope.plan_jobs("pull_request", payload, [changed], jobs, proof=proof)
    assert proven.get("dev-image") == ()


@pytest.mark.parametrize(
    "changed", ["tools/dev/tests/test_doctor.py", "tools/dev/tests/__init__.py"]
)
def test_a_change_to_a_tools_dev_test_alone_plans_no_dev_image_check(
    changed: str,
) -> None:
    """The tests under tools/dev/tests/ never reach the dev image and the gate
    runs them, so a ready pull request changing only one plans no dev image
    check."""
    jobs = scope.load_config(ROOT / scope.SETTINGS).jobs
    payload: dict[str, object] = {"pull_request": {"draft": False, "labels": []}}
    planned = scope.plan_jobs("pull_request", payload, [changed], jobs)
    assert planned.get("dev-image") == ()


def _planned_image_targets(
    jobs: dict[str, scope.Job], schedule: scope.Schedule | None, cron: str
) -> dict[str, tuple[str, ...]]:
    """What a `schedule` event with `cron` plans over `jobs`, for the image jobs,
    given a proof naming all three image targets for exactly the tree: a
    scheduled run reads no proof, so the scan is the net under one that skipped
    it. The checked-out commit is a month old, so the weekly run finds nothing
    moved and runs only the `weekly` jobs."""
    now = datetime(2026, 1, 15, tzinfo=UTC)
    payload: dict[str, object] = {"schedule": cron}
    run = scope.scheduled_run(payload, schedule, now - timedelta(days=30), now)
    proof = Proof("a" * 40, ("images-smoke", "images-scan", "dev-image-check"))
    planned = scope.plan_jobs(
        "schedule",
        payload,
        [],
        jobs,
        proof=proof,
        scheduled=scope.Scheduled(run, schedule),
    )
    return {
        name: planned[name] for name in ("images", "dev-image") if planned.get(name)
    }


def test_the_weekly_run_plans_the_images_and_not_the_dev_image() -> None:
    """The weekly cron plans every target of the production images over the
    repository's own table and leaves the dev image to the monthly run. The
    same holds for a table without the containers module, which plans nothing;
    a schedule that moves the dev image to `weekly` plans it, so the check can
    fail in every selection."""
    config = scope.load_config(ROOT / scope.SETTINGS)
    schedule = config.schedule
    assert schedule is not None
    expected: dict[str, tuple[str, ...]] = {}
    if "images" in config.jobs or not ANSWERS.exists():
        expected["images"] = ("images-smoke", "images-scan")
    assert _planned_image_targets(config.jobs, schedule, "17 3 * * 0") == expected
    # A repository without the containers module: no images job, no weekly list.
    stripped = {name: job for name, job in config.jobs.items() if name != "images"}
    bare = scope.Schedule(schedule.full, (), schedule.monthly)
    assert _planned_image_targets(stripped, bare, "17 3 * * 0") == {}
    moved = scope.Schedule(schedule.full, ("dev-image",), ())
    assert _planned_image_targets(config.jobs, moved, "17 3 * * 0") == {
        "dev-image": ("dev-image-check",)
    }


def test_the_monthly_run_plans_every_image_target() -> None:
    """The monthly cron, the table's `full`, plans every target of both image
    jobs whatever a proof says; the same check fails on a copy of the table
    without `[jobs.dev-image]`."""
    config = scope.load_config(ROOT / scope.SETTINGS)
    schedule = config.schedule
    assert schedule is not None
    expected: dict[str, tuple[str, ...]] = {"dev-image": ("dev-image-check",)}
    if "images" in config.jobs or not ANSWERS.exists():
        expected["images"] = ("images-smoke", "images-scan")
    monthly = _planned_image_targets(config.jobs, schedule, schedule.full)
    assert monthly == expected
    without = {name: job for name, job in config.jobs.items() if name != "dev-image"}
    assert _planned_image_targets(without, schedule, schedule.full) != expected


# The files the repository's linters read, beside the code they lint: what a
# linter says about a file it did not change can differ when one of these does.
# A file a generated repository lacks is not checked there.
LINT_INPUTS = (
    ".ruff.toml",
    "pyproject.toml",
    "uv.lock",
    ".python-version",
    ".yamllint.yml",
    ".codespellignore",
    ".gitignore",
    ".agents/project.toml",
    ".github/workflows/ci.yml",
    ".github/ci.toml",
    "containers/packages/toolchain.env",
    "tools/quality/lint_contract_test.sh",
    "tools/ci/scope.py",
    "package.json",
    "pnpm-lock.yaml",
    "pnpm-workspace.yaml",
    ".nvmrc",
    ".clang-format",
    ".clang-tidy",
    ".bazelrc",
    "MODULE.bazel",
)
# Configuration of the web linters that sit in each package, found in the tree.
PACKAGE_LINT_INPUTS = ("eslint.config.*", ".prettierrc*", "package.json")


# Configuration names a narrowed linter would read if a project added one, wherever
# it sits. They need not exist: a narrowed run lints only the changed files, so a
# new one of these must widen it before anyone depends on it.
POSSIBLE_LINT_INPUTS = (
    "python/pkg/.ruff.toml",
    "python/pkg/ruff.toml",
    "tools/x/.shellcheckrc",
    "shellcheckrc",
    ".codespellrc",
    "setup.cfg",
    "tools/dev/install-tools.sh",
)
# The same for the C++ linters, checked only where the repository has C++.
POSSIBLE_CPP_LINT_INPUTS = (
    "tools/cpp/sources.py",
    # The code that picks the tests a narrowed run executes, and what it reads.
    "tools/cpp/affected.py",
    "tools/cpp/roots.py",
    "tools/cpp/roots.txt",
    ".bazelignore",
    # The host compiler Bazel builds with, which the setup action installs.
    "containers/packages/ubuntu-cpp.txt",
)


def test_narrow_widens_on_every_possible_lint_input() -> None:
    narrow = scope.load_config(ROOT / scope.SETTINGS).narrow
    assert narrow is not None
    names = list(POSSIBLE_LINT_INPUTS)
    # Content that survives the scaffold's `init`, which drops the marker lines.
    if "MODULE.bazel" in narrow.widen:
        names += POSSIBLE_CPP_LINT_INPUTS
    unwidened = [
        name
        for name in names
        if not any(scope.matches(glob, name) for glob in narrow.widen)
    ]
    assert unwidened == []


def test_narrow_widens_on_every_lint_input() -> None:
    narrow = scope.load_config(ROOT / scope.SETTINGS).narrow
    assert narrow is not None
    assert narrow.max_files == 200
    inputs = [name for name in LINT_INPUTS if (ROOT / name).exists()]
    inputs += sorted(
        path.relative_to(ROOT).as_posix()
        for root in ("apps", "packages")
        for pattern in PACKAGE_LINT_INPUTS
        for path in (ROOT / root).glob(f"*/{pattern}")
    )
    assert ".ruff.toml" in inputs, "the repository has no ruff configuration"
    unwidened = [
        name
        for name in inputs
        if not any(scope.matches(glob, name) for glob in narrow.widen)
    ]
    assert unwidened == []
    # A source file widens nothing, so a one-file change is still narrowed.
    assert not any(scope.matches(glob, "tools/dev/doctor.sh") for glob in narrow.widen)
    assert not any(scope.matches(glob, "docs/README.md") for glob in narrow.widen)


def test_the_mapped_commands_widen_both_narrowings() -> None:
    """Under `runner = "commands"` the gate runs `.agents/project.toml`'s
    commands, so a change to that file is checked in full: it widens the
    narrowed linters and the scoped gate alike, whatever area label it carries."""
    config = scope.load_config(ROOT / scope.SETTINGS)
    if config.runner != "commands":
        pytest.skip("the gate runs make targets here")
    overlay = ".agents/project.toml"
    assert config.narrow is not None
    assert any(scope.matches(glob, overlay) for glob in config.narrow.widen)
    scopes = scope.load_scopes(ROOT / scope.SCOPES)
    assert any(scope.matches(glob, overlay) for glob in scopes.widen)
    payload: dict[str, object] = {
        "pull_request": {"draft": False, "labels": [{"name": "ci:docs"}]}
    }
    decision = scope.decide("pull_request", payload, [overlay], scopes)
    assert decision.mode == "full", decision.reason


def test_the_guide_states_the_narrowing_limits_as_their_sources_do() -> None:
    # The guide states the narrowing's limits in prose; each is held to the one
    # place that defines it, so neither can drift. The Bazel file set it names
    # is held to tools/cpp/affected.py by that stack's own tests.
    guide = (ROOT / "docs" / "development" / "ci.md").read_text(encoding="utf-8")
    narrow = scope.load_config(ROOT / scope.SETTINGS).narrow
    assert narrow is not None
    prose = " ".join(guide.split())
    assert f"`max_files`, a positive integer ({narrow.max_files} here)" in prose
    kib = scope.MAX_CHANGED_BYTES // 1024
    assert scope.MAX_CHANGED_BYTES == kib * 1024
    assert f"more than {kib} KiB (`MAX_CHANGED_BYTES`" in prose


JOBS = """
[jobs.images]
paths = ["containers/**"]
targets = ["images-smoke"]

[jobs.dev-image]
paths = ["containers/dev/**"]
targets = ["dev-image-smoke"]
"""


def _schedule(text: str) -> scope.Schedule | None:
    return scope.parse_config(JOBS + text, "ci.toml").schedule


def test_schedule_is_read_from_its_table() -> None:
    assert _schedule(
        '[schedule]\nfull = "0 4 1 * *"\nweekly = ["images"]\nmonthly = ["dev-image"]\n'
    ) == scope.Schedule("0 4 1 * *", ("images",), ("dev-image",))


def test_schedule_lists_default_to_empty() -> None:
    assert _schedule('[schedule]\nfull = "0 4 1 * *"\n') == scope.Schedule("0 4 1 * *")


def test_no_schedule_table_yields_no_schedule() -> None:
    assert _schedule("") is None
    assert scope.parse_config("", "ci.toml").schedule is None


@pytest.mark.parametrize(
    ("text", "message"),
    [
        ('[schedule]\nfull = "0 4 1 * *"\nbogus = 1\n', "unknown key"),
        ('[schedule]\nweekly = ["images"]\n', "full"),
        ("[schedule]\nfull = 5\n", "full"),
        ('[schedule]\nfull = ""\n', "full"),
        ('[schedule]\nfull = "0 4 1 * *"\nweekly = ["nope"]\n', "nope"),
        ('[schedule]\nfull = "0 4 1 * *"\nmonthly = ["nope"]\n', "nope"),
        ('[schedule]\nfull = "0 4 1 * *"\nweekly = "images"\n', "weekly"),
        (
            '[schedule]\nfull = "0 4 1 * *"\n'
            'weekly = ["images"]\nmonthly = ["images"]\n',
            "both",
        ),
        ('[schedule]\nfull = "0 4 1 * *"\nweekly = ["images", "images"]\n', "twice"),
    ],
)
def test_a_bad_schedule_is_refused(text: str, message: str) -> None:
    with pytest.raises(scope.ScopeError, match=message):
        _schedule(text)


# --- the gate's steps, as leaves ---------------------------------------------


def make_variable(name: str) -> tuple[str, ...]:
    """What make itself says `name` is in the Makefile, read through an include."""
    probe = f"include {ROOT / 'Makefile'}\nshow:\n\t@echo $({name})\n"
    done = subprocess.run(
        # Like the tool's own call: under a parent make, as `make ci-verify`
        # runs the suite, make otherwise prints its directory into stdout.
        ["make", "-s", "--no-print-directory", "-f", "-", "show"],
        cwd=ROOT,
        input=probe,
        check=True,
        capture_output=True,
        text=True,
    )
    return tuple(done.stdout.split())


needs_makefile = pytest.mark.skipif(
    not (ROOT / "Makefile").exists(),
    reason="no Makefile: .github/ci.toml lists the steps, as test_targets checks",
)


@needs_makefile
def test_ci_steps_holds_under_a_parent_make(monkeypatch: pytest.MonkeyPatch) -> None:
    # `make ci-verify` runs `make test-py`, which runs this suite, so every make
    # the tests start is nested and inherits -w through MAKEFLAGS.
    monkeypatch.setenv("MAKELEVEL", "2")
    monkeypatch.setenv("MAKEFLAGS", "w")
    test_ci_steps_lists_each_steps_leaves()


@needs_makefile
def test_ci_steps_lists_each_steps_leaves() -> None:
    done = subprocess.run(
        ["make", "-s", "--no-print-directory", "ci-steps"],
        cwd=ROOT,
        check=True,
        capture_output=True,
        text=True,
    )

    lines = done.stdout.splitlines()
    assert lines == [
        "agents agents-check",
        *(
            " ".join([step, *make_variable(variable)])
            for step, variable in [
                ("lint", "LINT"),
                ("format", "FORMAT_CHECK"),
                ("typecheck", "TYPECHECK"),
                ("test", "TESTS"),
                ("build", "BUILD"),
            ]
        ),
    ]
    assert "lint-py" in lines[1].split()
    # What the tool reads from make is those same lines.
    assert proof.parse_steps(done.stdout) == {
        line.split()[0]: tuple(line.split()[1:]) for line in lines
    }
