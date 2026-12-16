"""The CI scope decision: what each gate step runs for an event, and how the
scope file's areas narrow a labeled pull request."""

from __future__ import annotations

import json
import os
import re
import subprocess
import sys
from collections.abc import Sequence
from datetime import UTC, datetime
from pathlib import Path

import pytest

from tools.ci import scope
from tools.ci.proof import Proof, find_proof

ROOT = Path(__file__).resolve().parents[3]

SCOPES = scope.Scopes(
    always={"lint": ("lint-shell",), "test": ("adr-check",)},
    widen=("Makefile", ".github/**"),
    areas={
        "python": scope.Area(
            "python",
            "the Python code",
            ("python/**", "tools/**"),
            {
                "lint": ("lint-py",),
                "format": ("format-check-py",),
                "typecheck": ("typecheck-py",),
                "test": ("test-py",),
                "build": (),
            },
        ),
        "docs": scope.Area(
            "docs",
            "the documentation",
            ("docs/**", "**/*.md"),
            dict.fromkeys(scope.STEPS, ()),
        ),
        "web": scope.Area(
            "web",
            "the web packages",
            ("apps/**",),
            {
                "lint": ("lint-web",),
                "format": ("format-check-web",),
                "typecheck": ("typecheck-web",),
                "test": ("test-web",),
                "build": ("build-web",),
            },
        ),
    },
)
FULL = {step: (target,) for step, target in scope.STEPS.items()}


def pull_request(*labels: str, draft: bool = False) -> dict[str, object]:
    return {"pull_request": {"draft": draft, "labels": [{"name": n} for n in labels]}}


def decide(
    *labels: str, files: list[str] | None = None, draft: bool = False
) -> scope.Decision:
    return scope.decide(
        "pull_request", pull_request(*labels, draft=draft), files, SCOPES
    )


TREE = "a" * 40
# `make -s ci-steps` as the plan job reads it, with the adapter check a step of its own.
STEPS = {
    "agents": ("agents-check",),
    "lint": ("lint-py", "lint-web"),
    "format": ("format-check-py", "format-check-web"),
    "typecheck": ("typecheck-py", "typecheck-web"),
    "test": ("test-py", "agents-check", "test-web"),
    "build": ("build-web",),
}


def everything() -> Proof:
    return Proof(TREE, tuple(dict.fromkeys(t for ts in STEPS.values() for t in ts)))


def test_a_push_runs_the_full_gate() -> None:
    decision = scope.decide("push", {}, [], SCOPES)
    assert (decision.mode, decision.targets) == ("full", FULL)


def test_a_ready_pull_request_without_an_area_label_runs_the_full_gate() -> None:
    assert decide(files=["python/a.py"]).targets == FULL
    assert decide("ci:full", "ci:python", files=["python/a.py"]).targets == FULL


def test_a_draft_runs_lint_and_formatting_only() -> None:
    decision = decide("ci:python", files=["python/a.py"], draft=True)
    assert decision.mode == "lint"
    assert decision.targets == {
        "lint": ("lint",),
        "format": ("format-check",),
        "typecheck": (),
        "test": (),
        "build": (),
    }
    assert decide("ci:full", draft=True).targets == FULL


def test_ci_skip_runs_nothing_whatever_else_the_pull_request_carries() -> None:
    decision = decide("ci:skip", "ci:full", files=["python/a.py"])
    assert decision.mode == "skip"
    assert not any(decision.targets.values())


def test_an_area_label_narrows_to_that_area_and_what_is_always_checked() -> None:
    decision = decide("ci:python", files=["python/a.py", "tools/b.py"])
    assert decision.mode == "narrowed"
    assert decision.areas == ("python",)
    assert decision.targets == {
        "lint": ("lint-shell", "lint-py"),
        "format": ("format-check-py",),
        "typecheck": ("typecheck-py",),
        "test": ("adr-check", "test-py"),
        "build": (),
    }


def test_a_changed_file_brings_in_its_area_whatever_the_labels_say() -> None:
    decision = decide("ci:docs", files=["docs/a.md", "apps/web/src/b.ts"])
    assert decision.areas == ("docs", "web")
    assert decision.targets["build"] == ("build-web",)
    assert "web for the files it changes" in decision.reason


def test_a_label_can_add_an_area_no_file_touches() -> None:
    decision = decide("ci:docs", "ci:web", files=["docs/a.md"])
    assert decision.areas == ("docs", "web")


@pytest.mark.parametrize(
    "files",
    [
        ["python/a.py", "Makefile"],
        ["docs/a.md", ".github/workflows/ci.yml"],
        ["docs/a.md", "LICENSE"],
        None,
    ],
    ids=["widened", "widened-under-an-area", "in-no-area", "unlisted"],
)
def test_what_cannot_be_narrowed_runs_the_full_gate(files: list[str] | None) -> None:
    decision = decide("ci:python", files=files)
    assert (decision.mode, decision.targets) == ("full", FULL)


def test_an_unknown_ci_label_is_named_and_otherwise_ignored() -> None:
    decision = decide("ci:python", "ci:nope", files=["python/a.py"])
    assert decision.mode == "narrowed"
    assert "ci:nope" in decision.reason
    assert decide("ci:nope", files=["python/a.py"]).mode == "full"


def test_globs_match_whole_paths() -> None:
    assert scope.matches("**/*.md", "README.md")
    assert scope.matches("**/*.md", "a/b/c.md")
    assert scope.matches("docs/**", "docs/a/b.txt")
    assert not scope.matches("docs/**", "docs")
    assert scope.matches("tools/*.py", "tools/a.py")
    assert not scope.matches("tools/*.py", "tools/a/b.py")
    assert not scope.matches("Makefile", "src/Makefile")


def test_the_scope_file_is_held_to_its_format(tmp_path: Path) -> None:
    path = tmp_path / "scopes.toml"
    for text, message in (
        ('[areas.Py]\ndescription = "d"\npaths = ["a"]\n', "not an area name"),
        ('[areas.full]\ndescription = "d"\npaths = ["a"]\n', "ci:full"),
        ('[areas.py]\ndescription = "d"\npaths = []\n', "at least one path"),
        ('[areas.py]\npaths = ["a"]\n', "description"),
        ('[areas.py]\ndescription = "d"\npaths = ["a"]\nlint = ["x y"]\n', "make"),
        # A trailing newline would add a line to $GITHUB_OUTPUT.
        ('[areas."py\\n"]\ndescription = "d"\npaths = ["a"]\n', "not an area name"),
        ('[areas.py]\ndescription = "d"\npaths = ["a"]\nlint = ["l\\n"]\n', "make"),
        ("[other]\n", "unknown table"),
    ):
        path.write_text(text, encoding="utf-8")
        with pytest.raises(scope.ScopeError, match=message):
            scope.load_scopes(path)
    assert scope.load_scopes(tmp_path / "missing.toml") == scope.Scopes()


def test_without_a_scope_file_no_label_narrows() -> None:
    decision = scope.decide(
        "pull_request", pull_request("ci:python"), ["python/a.py"], scope.Scopes()
    )
    assert decision.targets == FULL


def test_the_command_line_prints_github_outputs(tmp_path: Path) -> None:
    scopes = tmp_path / "scopes.toml"
    scopes.write_text(
        '[always]\nlint = ["lint-shell"]\n'
        '[areas.docs]\ndescription = "the docs"\npaths = ["docs/**"]\n',
        encoding="utf-8",
    )
    event = tmp_path / "event.json"
    event.write_text(json.dumps(pull_request("ci:docs")), encoding="utf-8")
    changed = tmp_path / "changed.txt"
    changed.write_text("docs/a.md\n", encoding="utf-8")
    result = subprocess.run(
        [
            sys.executable,
            "-m",
            "tools.ci.scope",
            "--scopes",
            str(scopes),
            "decide",
            "--event-name",
            "pull_request",
            "--event-path",
            str(event),
            "--changed-files",
            str(changed),
        ],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    lines = dict(line.split("=", 1) for line in result.stdout.splitlines())
    assert lines["mode"] == "narrowed"
    assert lines["areas"] == "docs"
    assert lines["lint"] == "lint-shell"
    assert lines["build"] == ""
    assert set(lines) == {"mode", "areas", "reason", "setup", "agents", *scope.STEPS}


def test_labels_prints_each_areas_label(tmp_path: Path) -> None:
    scopes = tmp_path / "scopes.toml"
    scopes.write_text(
        '[areas.docs]\ndescription = "CI: the docs"\npaths = ["docs/**"]\n',
        encoding="utf-8",
    )
    result = subprocess.run(
        [
            sys.executable,
            "-m",
            "tools.ci.scope",
            "--scopes",
            str(scopes),
            "labels",
        ],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=True,
    )
    assert result.stdout == "ci:docs\tCI: the docs\n"


def test_a_full_proof_skips_every_step() -> None:
    decision = scope.decide("push", {}, [], SCOPES, steps=STEPS, proof=everything())
    assert (decision.mode, decision.targets) == ("full", dict.fromkeys(scope.STEPS, ()))
    assert TREE in decision.reason


def test_a_partial_proof_runs_only_the_unproven_leaves() -> None:
    proof = Proof(TREE, ("lint-py", "lint-web", "format-check-py", "test-py"))
    decision = scope.decide("push", {}, [], SCOPES, steps=STEPS, proof=proof)
    assert decision.mode == "full"
    assert decision.targets == {
        "lint": (),
        "format": ("format-check-web",),
        "typecheck": ("typecheck-py", "typecheck-web"),
        # agents-check is a plain leaf: it is run when the proof does not name it.
        "test": ("agents-check", "test-web"),
        "build": ("build-web",),
    }
    assert "lint" in decision.reason
    assert "unproven" in decision.reason


def test_a_proof_narrows_a_draft_and_an_area_run() -> None:
    proof = Proof(TREE, ("lint-py", "format-check-py"))
    draft = scope.decide(
        "pull_request",
        pull_request(draft=True),
        None,
        SCOPES,
        steps=STEPS,
        proof=proof,
    )
    # A draft's aggregates lint and format-check are their leaves, less the proof.
    assert draft.mode == "lint"
    assert draft.targets == {
        "lint": ("lint-web",),
        "format": ("format-check-web",),
        "typecheck": (),
        "test": (),
        "build": (),
    }
    narrowed = scope.decide(
        "pull_request",
        pull_request("ci:python"),
        ["python/a.py"],
        SCOPES,
        steps=STEPS,
        proof=Proof(TREE, ("lint-py", "lint-shell", "test-py", "adr-check")),
    )
    # The area's own leaves are kept or dropped by name; a proof never adds one.
    assert narrowed.mode == "narrowed"
    assert narrowed.targets == {
        "lint": (),
        "format": ("format-check-py",),
        "typecheck": ("typecheck-py",),
        "test": (),
        "build": (),
    }


def test_a_proof_needs_the_steps_to_compare_against() -> None:
    with pytest.raises(scope.ScopeError, match="steps"):
        scope.decide("push", {}, [], SCOPES, proof=everything())


def test_without_a_proof_the_steps_change_nothing() -> None:
    decision = scope.decide("push", {}, [], SCOPES, steps=STEPS)
    assert decision.targets == FULL
    assert TREE not in decision.reason


def test_a_step_with_no_leaves_is_not_credited_to_the_proof() -> None:
    steps = {**STEPS, "build": ()}
    decision = scope.decide(
        "push", {}, [], SCOPES, steps=steps, proof=Proof(TREE, ("lint-py",))
    )
    assert decision.targets["build"] == ()
    assert "skipped no step" in decision.reason


def test_an_aggregate_whose_step_has_no_line_is_an_error() -> None:
    steps = {step: leaves for step, leaves in STEPS.items() if step != "test"}
    with pytest.raises(scope.ScopeError, match="no line for test"):
        scope.decide(
            "push", {}, [], SCOPES, steps=steps, proof=Proof(TREE, ("lint-py",))
        )


# --- reading the proof from the checked-out commit --------------------------


def git(repo: Path, *args: str, stdin: str | None = None) -> str:
    result = subprocess.run(
        ["git", "-C", str(repo), *args],
        input=stdin,
        capture_output=True,
        text=True,
        check=True,
    )
    return result.stdout.strip()


@pytest.fixture
def repo(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    """A Git repository whose configuration comes from nowhere but itself."""
    for name in [n for n in os.environ if n.startswith("GIT_")]:
        monkeypatch.delenv(name)
    monkeypatch.setenv("GIT_CONFIG_GLOBAL", os.devnull)
    monkeypatch.setenv("GIT_CONFIG_NOSYSTEM", "1")
    path = tmp_path / "repo"
    path.mkdir()
    git(path, "init", "-q", "-b", "main")
    git(path, "config", "user.name", "Test")
    git(path, "config", "user.email", "test@example.com")
    git(path, "config", "commit.gpgsign", "false")
    return path


def commit_file(repo: Path, name: str, message: str, content: str | None = None) -> str:
    """Commit one file; `message` may hold `{tree}`, the tree it commits."""
    path = repo / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(name if content is None else content, encoding="utf-8")
    git(repo, "add", name)
    tree = git(repo, "write-tree")
    git(repo, "commit", "-q", "-F", "-", stdin=message.format(tree=tree))
    return tree


def merge_of_a_proven_branch(repo: Path, main_moves: bool) -> str:
    """Check out a pull request's merge commit; the proven branch's tree."""
    commit_file(repo, "base.txt", "Base")
    git(repo, "checkout", "-q", "-b", "feature")
    proven = commit_file(repo, "feature.txt", "Add it\n\nCI-Verified: {tree} lint-py")
    git(repo, "checkout", "-q", "main")
    if main_moves:
        commit_file(repo, "other.txt", "Move main")
    git(repo, "merge", "-q", "--no-ff", "-m", "Merge the pull request", "feature")
    return proven


def same_repository(*, head: str = "o/r") -> dict[str, object]:
    return {
        "pull_request": {
            "head": {"repo": {"full_name": head}},
            "base": {"repo": {"full_name": "o/r"}},
        }
    }


def test_reads_the_proof_of_the_pull_requests_head(repo: Path) -> None:
    proven = merge_of_a_proven_branch(repo, main_moves=False)
    tree = scope.tree_under_test(repo)
    assert tree == proven
    messages = scope.candidate_messages(repo)
    assert [commit for commit, _ in messages] == [
        git(repo, "rev-parse", "HEAD"),
        git(repo, "rev-parse", "HEAD^2"),
    ]
    proof, notes = scope.proof_for_event(
        "pull_request", same_repository(), messages, tree, find_proof
    )
    assert proof == Proof(proven, ("lint-py",))
    assert notes == []


def test_ignores_a_proof_for_another_tree(repo: Path) -> None:
    proven = merge_of_a_proven_branch(repo, main_moves=True)
    tree = scope.tree_under_test(repo)
    assert tree != proven
    proof, notes = scope.proof_for_event(
        "pull_request",
        same_repository(),
        scope.candidate_messages(repo),
        tree,
        find_proof,
    )
    assert proof is None
    assert len(notes) == 1
    assert proven in notes[0]
    assert tree in notes[0]


def test_a_commit_without_a_second_parent_is_the_only_candidate(repo: Path) -> None:
    tree = commit_file(repo, "a.txt", "Add it\n\nCI-Verified: {tree} lint-py")
    messages = scope.candidate_messages(repo)
    assert len(messages) == 1
    proof, _ = scope.choose_proof(messages, scope.tree_under_test(repo), find_proof)
    assert proof == Proof(tree, ("lint-py",))


def test_finds_a_proof_in_a_squashed_message(repo: Path) -> None:
    tree = commit_file(
        repo,
        "a.txt",
        "Add it (#12)\n\nCI-Verified: {tree} lint-py test-py\n\n* more text\n",
    )
    proof, notes = scope.choose_proof(
        scope.candidate_messages(repo), scope.tree_under_test(repo), find_proof
    )
    assert proof == Proof(tree, ("lint-py", "test-py"))
    assert notes == []


def test_the_checked_out_commits_own_proof_comes_first(repo: Path) -> None:
    merge_of_a_proven_branch(repo, main_moves=False)
    tree = scope.tree_under_test(repo)
    git(
        repo,
        "commit",
        "-q",
        "--amend",
        "-m",
        f"Merge it\n\nCI-Verified: {tree} test-py",
    )
    proof, _ = scope.choose_proof(scope.candidate_messages(repo), tree, find_proof)
    assert proof == Proof(tree, ("test-py",))


def test_names_every_line_it_ignored() -> None:
    other = "b" * 40
    messages = [
        ("c1", f"Subject\n\nCI-Verified: {other} lint-py\nCI-Verified: nonsense\n"),
        (
            "c2",
            f"Subject\n\nCI-Verified: {TREE} lint-py\nCI-Verified: {TREE} test-py\n",
        ),
    ]
    proof, notes = scope.choose_proof(messages, TREE, find_proof)
    assert proof == Proof(TREE, ("test-py",))
    assert len(notes) == 3
    assert "nonsense" in notes[0] and "tree id" in notes[0]
    assert other in notes[1] and "c1" in notes[1]
    assert "lint-py" in notes[2] and "c2" in notes[2]


def test_ignores_a_proof_from_a_fork(repo: Path) -> None:
    merge_of_a_proven_branch(repo, main_moves=False)
    tree = scope.tree_under_test(repo)
    messages = scope.candidate_messages(repo)
    assert scope.choose_proof(messages, tree, find_proof)[0] is not None
    proof, notes = scope.proof_for_event(
        "pull_request", same_repository(head="fork/r"), messages, tree, find_proof
    )
    assert proof is None
    assert len(notes) == 1
    head = git(repo, "rev-parse", "HEAD^2")
    assert head[:12] in notes[0]
    assert tree in notes[0]
    assert "lint-py" in notes[0]
    assert notes[0].startswith(f"{head[:12]}: ignored (a fork's pull request counts no")
    assert "another proof" not in notes[0]


def test_a_fork_with_two_proofs_for_the_tree_names_both() -> None:
    message = f"Subject\n\nCI-Verified: {TREE} lint-py\nCI-Verified: {TREE} test-py\n"
    proof, notes = scope.proof_for_event(
        "pull_request",
        same_repository(head="fork/r"),
        [("c" * 40, message)],
        TREE,
        find_proof,
    )
    assert proof is None
    assert len(notes) == 2
    assert "lint-py" in notes[0] and "test-py" in notes[1]
    for note in notes:
        assert "c" * 12 in note and TREE in note
        assert "a fork's pull request counts no proof" in note
        assert "another proof" not in note


def test_a_fork_without_a_proof_has_nothing_to_name() -> None:
    proof, notes = scope.proof_for_event(
        "pull_request",
        same_repository(head="fork/r"),
        [("c1", "Subject\n")],
        TREE,
        find_proof,
    )
    assert proof is None
    assert notes == []


def test_a_deleted_fork_counts_as_a_fork() -> None:
    payload = {
        "pull_request": {
            "head": {"repo": None},
            "base": {"repo": {"full_name": "o/r"}},
        }
    }
    assert scope.is_fork(payload)
    assert not scope.is_fork(same_repository())


def test_a_pull_request_payload_without_repositories_is_an_error() -> None:
    with pytest.raises(scope.ScopeError, match="base"):
        scope.is_fork({"pull_request": {"head": {"repo": {"full_name": "o/r"}}}})
    with pytest.raises(scope.ScopeError, match="pull_request"):
        scope.is_fork({})


@pytest.mark.parametrize(
    ("head", "field"),
    [
        ({}, "pull_request.head"),
        ({"head": "x"}, "pull_request.head"),
        ({"head": {}}, "pull_request.head.repo"),
        ({"head": {"repo": "o/r"}}, "pull_request.head.repo"),
        ({"head": {"repo": {}}}, "pull_request.head.repo.full_name"),
        ({"head": {"repo": {"full_name": ""}}}, "pull_request.head.repo.full_name"),
        ({"head": {"repo": {"full_name": 7}}}, "pull_request.head.repo.full_name"),
    ],
)
def test_a_malformed_head_is_an_error_not_a_fork(
    head: dict[str, object], field: str
) -> None:
    base = {"repo": {"full_name": "o/r"}}
    payload = {"pull_request": {**head, "base": base}}
    with pytest.raises(scope.ScopeError, match="^" + re.escape(field) + " "):
        scope.is_fork(payload)


def test_a_push_may_honor_a_proof() -> None:
    messages = [("c1", f"Subject\n\nCI-Verified: {TREE} lint-py\n")]
    proof, notes = scope.proof_for_event("push", {}, messages, TREE, find_proof)
    assert proof == Proof(TREE, ("lint-py",))
    assert notes == []


@pytest.mark.parametrize("event", ["pull_request_target", "schedule", "merge_group"])
def test_any_other_event_counts_no_proof(event: str) -> None:
    messages = [("c1", f"Subject\n\nCI-Verified: {TREE} lint-py\n")]
    proof, notes = scope.proof_for_event(
        event, same_repository(), messages, TREE, find_proof
    )
    assert proof is None
    assert f"a {event} event counts no proof" in notes
    assert not any("another proof" in note for note in notes)


def test_a_shared_found_for_identical_messages_keeps_every_note() -> None:
    line = f"CI-Verified: {TREE} lint-py\nCI-Verified: {TREE} test-py\n"
    shared = find_proof(f"Subject\n\n{line}")
    messages = [("a" * 40, "m"), ("b" * 40, "m")]
    proof, notes = scope.choose_proof(messages, TREE, lambda _: shared)
    assert proof == Proof(TREE, ("test-py",))
    assert len(notes) == 3  # the first message's lint-py, the second's both
    assert sum("lint-py" in note for note in notes) == 2
    assert sum("test-py" in note for note in notes) == 1


# --- the command line reads the proof ----------------------------------------

ZEROS = "0" * 40
STEPS_TEXT = "".join(f"{' '.join((step, *leaves))}\n" for step, leaves in STEPS.items())


def run_decide(
    cwd: Path,
    tmp_path: Path,
    *,
    steps: str | None,
    event: str = "push",
    payload: dict[str, object] | None = None,
    settings: Path | None = None,
    subcommand: str = "decide",
    scopes: Path | None = None,
    extra: Sequence[str] = (),
) -> subprocess.CompletedProcess[str]:
    """`python -m tools.ci.scope decide`, or `subcommand`, in `cwd`, the
    checkout under test.

    A push with no payload given arrives as GitHub sends one that moved `main`
    by the checked-out commit alone: its `before` is the commit's first parent."""
    if payload is None and event == "push":
        parent = subprocess.run(
            ["git", "-C", str(cwd), "rev-parse", "-q", "--verify", "HEAD^1"],
            capture_output=True,
            text=True,
            check=False,
        )
        payload = {"before": parent.stdout.strip() or ZEROS}
    event_file = tmp_path / "event.json"
    event_file.write_text(json.dumps(payload or {}), encoding="utf-8")
    command = [
        sys.executable,
        "-m",
        "tools.ci.scope",
        subcommand,
        "--event-name",
        event,
        "--event-path",
        str(event_file),
    ]
    if steps is not None:
        steps_file = tmp_path / "ci-steps.txt"
        steps_file.write_text(steps, encoding="utf-8")
        command += ["--steps", str(steps_file)]
    command += list(extra)
    if settings is not None:
        command = [*command[:3], "--settings", str(settings), *command[3:]]
    if scopes is not None:
        command = [*command[:3], "--scopes", str(scopes), *command[3:]]
    # The checkout under test is not this repository: tools.ci comes from ROOT.
    env = {**os.environ, "PYTHONPATH": str(ROOT)}
    return subprocess.run(
        command, cwd=cwd, env=env, capture_output=True, text=True, check=False
    )


def outputs(result: subprocess.CompletedProcess[str]) -> dict[str, str]:
    assert result.returncode == 0, result.stderr
    # Every line is one key=value: nothing a commit says adds a line.
    return dict(line.split("=", 1) for line in result.stdout.splitlines())


ALL_LEAVES = " ".join(dict.fromkeys(t for ts in STEPS.values() for t in ts))


def test_prints_the_setup_and_adapter_outputs(tmp_path: Path) -> None:
    # No steps file, no proof is read: the setup action and the adapter check run.
    lines = outputs(run_decide(ROOT, tmp_path, steps=None))
    assert lines["setup"] == "true"
    assert lines["agents"] == "agents-check"
    assert lines["lint"] == "lint"


def test_a_full_proof_on_the_command_line_leaves_nothing_to_run(
    repo: Path, tmp_path: Path
) -> None:
    commit_file(repo, "base.txt", "Base")  # a push has a first parent
    tree = commit_file(repo, "a.txt", f"Add it\n\nCI-Verified: {{tree}} {ALL_LEAVES}")
    lines = outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT))
    assert lines["setup"] == ""
    assert lines["agents"] == ""
    assert {lines[step] for step in scope.STEPS} == {""}
    assert tree in lines["reason"]
    assert "agents" in lines["reason"]


def test_a_partial_proof_on_the_command_line_keeps_the_setup(
    repo: Path, tmp_path: Path
) -> None:
    commit_file(repo, "base.txt", "Base")  # a push has a first parent
    commit_file(
        repo,
        "a.txt",
        "Add it\n\nCI-Verified: {tree} agents-check lint-py lint-web",
    )
    lines = outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT))
    assert (lines["setup"], lines["agents"], lines["lint"]) == ("true", "", "")
    # Leaves the proof does not name are what the unproven steps run.
    assert lines["format"] == "format-check-py format-check-web"
    assert lines["test"] == "test-py test-web"


def test_a_proof_naming_only_the_adapter_check_still_installs(
    repo: Path, tmp_path: Path
) -> None:
    commit_file(repo, "base.txt", "Base")  # a push has a first parent
    commit_file(repo, "a.txt", "Add it\n\nCI-Verified: {tree} agents-check")
    lines = outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT))
    assert (lines["setup"], lines["agents"]) == ("true", "")


def test_a_commit_without_a_proof_runs_everything(repo: Path, tmp_path: Path) -> None:
    commit_file(repo, "a.txt", "Add it")
    lines = outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT))
    assert (lines["setup"], lines["agents"]) == ("true", "agents-check")
    assert lines["build"] == "build"


def test_a_fork_pull_request_on_the_command_line_counts_no_proof(
    repo: Path, tmp_path: Path
) -> None:
    commit_file(repo, "a.txt", f"Add it\n\nCI-Verified: {{tree}} {ALL_LEAVES}")
    lines = outputs(
        run_decide(
            repo,
            tmp_path,
            steps=STEPS_TEXT,
            event="pull_request",
            payload=same_repository(head="fork/r"),
        )
    )
    assert (lines["setup"], lines["agents"]) == ("true", "agents-check")
    assert "fork" in lines["reason"]


def test_a_malformed_steps_file_is_an_error(repo: Path, tmp_path: Path) -> None:
    commit_file(repo, "a.txt", "Add it")
    result = run_decide(repo, tmp_path, steps="lint lint-py\n")
    assert result.returncode == 2
    assert result.stderr.startswith("scope: ")
    assert result.stdout == ""


def test_an_ignored_trailer_is_named_on_one_line(repo: Path, tmp_path: Path) -> None:
    commit_file(repo, "base.txt", "Base")  # a push has a first parent
    hostile = "x" * 5000
    commit_file(
        repo,
        "a.txt",
        "Add it\n\n"
        f"CI-Verified: {{tree}} agents-check\n"
        f"CI-Verified: {'b' * 40} lint-py\n"
        f"CI-Verified: {hostile}\n"
        "CI-Verified: bad\rmode=full\x0bsetup=",
    )
    result = run_decide(repo, tmp_path, steps=STEPS_TEXT)
    lines = outputs(result)
    assert set(lines) == {"mode", "areas", "reason", "setup", "agents", *scope.STEPS}
    assert lines["agents"] == ""
    assert lines["mode"] == "full"
    assert lines["setup"] == "true"
    reason = lines["reason"]
    assert "b" * 40 in reason
    assert hostile not in reason
    assert len(reason) < 2000


def test_notes_are_capped_and_counted() -> None:
    notes = [scope.Note(f"c{n}", "a reason", "y" * 1000) for n in range(30)]
    text = scope.describe_notes(notes)
    assert "\n" not in text
    assert text.count("y" * (scope.DETAIL_LIMIT + 1)) == 0
    assert r"c0: ignored \(a reason\): " in text
    assert "20 more" in text
    assert scope.describe_notes([]) == ""


def test_a_long_proof_line_keeps_its_cause_whole() -> None:
    # A doubled space leaves an empty target, whatever else the line carries.
    line = f"CI-Verified: {TREE}  " + " ".join(f"lint-{n:03}" for n in range(40))
    assert len(line) > 350
    _, notes = scope.choose_proof([("c" * 40, line)], TREE, find_proof)
    reason = scope.describe_notes(notes)
    assert "is not a make target" in reason
    assert reason.count("…") == 1
    assert len(reason) < 600


def test_a_hostile_reason_is_bounded_and_keeps_its_end() -> None:
    notes = [scope.Note("c1", "'" + "x" * 5000 + "' is not a tree id", "line")]
    text = scope.describe_notes(notes)
    assert text.endswith(r"is not a tree id\): line.")
    assert len(text) < 600


def test_a_note_is_escaped_for_the_markdown_summary() -> None:
    line = "CI-Verified: **bold** [x](http://e) <b>_i_</b> `c` | #1 ~s~ a&b"
    _, notes = scope.proof_for_event(
        "pull_request",
        same_repository(head="fork/r"),
        [("c" * 40, f"Subject\n\n{line}\n")],
        TREE,
        find_proof,
    )
    text = scope.describe_notes(notes)
    assert "\n" not in text
    assert r"\*\*bold\*\*" in text
    assert r"\[x\]\(http://e\)" in text
    assert r"\<b\>\_i\_\</b\>" in text
    assert r"\`c\` \| \#1 \~s\~ a\&b" in text
    assert "**" not in text.replace(r"\*", "")


def test_the_adapter_check_is_the_agents_line_of_the_steps() -> None:
    steps = {**STEPS, "agents": ("agents-lint",)}
    proof = Proof(TREE, ("agents-lint",))
    decision = scope.decide("push", {}, [], SCOPES, steps=steps, proof=proof)
    assert decision.agents == ()
    assert decision.targets["lint"] == ("lint-py", "lint-web")
    # The constant is not what the steps' adapter check is compared as.
    proof = Proof(TREE, ("agents-check",))
    decision = scope.decide("push", {}, [], SCOPES, steps=steps, proof=proof)
    assert decision.agents == ("agents-lint",)
    assert decision.setup


def test_without_steps_the_adapter_check_is_the_default() -> None:
    assert scope.decide("push", {}, [], SCOPES).agents == (scope.ADAPTER_CHECK,)


def test_a_proof_needs_the_agents_line_of_the_steps() -> None:
    steps = {step: leaves for step, leaves in STEPS.items() if step != "agents"}
    with pytest.raises(scope.ScopeError, match="no line for agents"):
        scope.decide(
            "push", {}, [], SCOPES, steps=steps, proof=Proof(TREE, ("lint-py",))
        )


# --- main: the setting in .github/ci.toml --------------------------------------


def checked_out_merge(repo: Path) -> tuple[list[tuple[str, str]], str]:
    """The messages and the tree of a checked-out merge of a proven branch."""
    merge_of_a_proven_branch(repo, main_moves=False)
    return scope.candidate_messages(repo), scope.tree_under_test(repo)


def test_main_honors_a_proof_for_the_merged_tree(repo: Path) -> None:
    proven = merge_of_a_proven_branch(repo, main_moves=False)
    proof, notes = scope.proof_for_event(
        "push",
        {},
        scope.candidate_messages(repo),
        scope.tree_under_test(repo),
        find_proof,
    )
    assert proof == Proof(proven, ("lint-py",))
    assert notes == []


def test_main_ignores_a_proof_for_another_tree(repo: Path) -> None:
    merge_of_a_proven_branch(repo, main_moves=True)
    proof, notes = scope.proof_for_event(
        "push",
        {},
        scope.candidate_messages(repo),
        scope.tree_under_test(repo),
        find_proof,
    )
    assert proof is None
    assert any("the tree under test is" in note for note in notes)


def test_the_full_setting_ignores_the_proof_on_main(repo: Path) -> None:
    messages, tree = checked_out_merge(repo)
    proof, notes = scope.proof_for_event(
        "push", {}, messages, tree, find_proof, scope.Settings(main="full")
    )
    assert proof is None
    assert notes[0] == (
        '`.github/ci.toml` sets main = "full": the push to main runs the full gate'
    )
    # The proof it did not count is named too.
    assert any("lint-py" in note for note in notes[1:])


def test_the_full_setting_leaves_a_pull_request_alone() -> None:
    messages = [("c1", f"Subject\n\nCI-Verified: {TREE} lint-py\n")]
    proof, _ = scope.proof_for_event(
        "pull_request",
        same_repository(),
        messages,
        TREE,
        find_proof,
        scope.Settings(main="full"),
    )
    assert proof == Proof(TREE, ("lint-py",))


def test_no_setting_file_trusts_the_proof(repo: Path, tmp_path: Path) -> None:
    proven = merge_of_a_proven_branch(repo, main_moves=False)
    # The checkout has no .github/ci.toml, and the command line is not told one.
    assert not (repo / ".github" / "ci.toml").exists()
    lines = outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT))
    assert lines["lint"] == "lint-web"
    assert proven in lines["reason"]


def merge_changing_settings(
    repo: Path, before: str | None, after: str, path: str = ".github/ci.toml"
) -> str:
    """Check out the merge of a branch that sets `path` to `after` and carries a
    proof for its tree, into a main that held `before` there (None: no file)."""
    commit_file(repo, "base.txt", "Base")
    if before is not None:
        commit_file(repo, path, "Set it", before)
    git(repo, "checkout", "-q", "-b", "feature")
    proven = commit_file(repo, path, "Change it\n\nCI-Verified: {tree} lint-py", after)
    git(repo, "checkout", "-q", "main")
    git(repo, "merge", "-q", "--no-ff", "-m", "Merge the pull request", "feature")
    return proven


FULL_TEXT = '[proof]\nmain = "full"\n'
TRUST_TEXT = '[proof]\nmain = "trust"\n'


def test_the_full_setting_in_the_file_runs_the_full_gate_on_main(
    repo: Path, tmp_path: Path
) -> None:
    merge_changing_settings(repo, FULL_TEXT, FULL_TEXT + "# touched\n")
    lines = outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT))
    assert (lines["setup"], lines["agents"]) == ("true", "agents-check")
    assert lines["lint"] == "lint"
    assert 'main = "full"' in lines["reason"]


def test_a_merge_cannot_turn_the_full_setting_off_for_itself(
    repo: Path, tmp_path: Path
) -> None:
    # The merged tree sets "trust" and carries a proof, but main said "full".
    merge_changing_settings(repo, FULL_TEXT, TRUST_TEXT)
    lines = outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT))
    assert lines["lint"] == "lint"
    assert lines["agents"] == "agents-check"
    assert "HEAD^1:.github/ci.toml" in lines["reason"]
    assert 'main = "full"' in lines["reason"]


def test_a_merge_cannot_turn_the_full_setting_on_for_itself(
    repo: Path, tmp_path: Path
) -> None:
    # The setting applies after it lands: main said "trust" before the merge.
    proven = merge_changing_settings(repo, TRUST_TEXT, FULL_TEXT)
    lines = outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT))
    assert lines["lint"] == "lint-web"
    assert proven in lines["reason"]


def test_a_first_parent_without_the_file_trusts_the_proof(
    repo: Path, tmp_path: Path
) -> None:
    proven = merge_changing_settings(repo, None, FULL_TEXT)
    lines = outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT))
    assert lines["lint"] == "lint-web"
    assert proven in lines["reason"]


def test_a_push_without_a_first_parent_runs_the_full_gate(
    repo: Path, tmp_path: Path
) -> None:
    commit_file(repo, "a.txt", "Only commit\n\nCI-Verified: {tree} lint-py")
    lines = outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT))
    assert (lines["setup"], lines["agents"]) == ("true", "agents-check")
    assert lines["lint"] == "lint"
    assert "first parent" in lines["reason"]
    assert "full gate" in lines["reason"]


def two_commits_on_main(repo: Path) -> str:
    """Main held "full" and then took two commits: the first sets "trust", the
    second carries a proof for its own tree. Returns main's tip before them."""
    commit_file(repo, "base.txt", "Base")
    commit_file(repo, ".github/ci.toml", "Set it", FULL_TEXT)
    before = git(repo, "rev-parse", "HEAD")
    commit_file(repo, ".github/ci.toml", "Trust it", TRUST_TEXT)
    commit_file(repo, "feature.txt", "Add it\n\nCI-Verified: {tree} lint-py")
    return before


def test_a_push_of_several_commits_cannot_set_the_setting_for_itself(
    repo: Path, tmp_path: Path
) -> None:
    # HEAD^1 is the first of the pushed commits, which says "trust"; main said
    # "full" before the push, and the setting is read from there.
    before = two_commits_on_main(repo)
    result = run_decide(repo, tmp_path, steps=STEPS_TEXT, payload={"before": before})
    lines = outputs(result)
    assert (lines["setup"], lines["agents"]) == ("true", "agents-check")
    assert lines["lint"] == "lint"
    assert f"{before}:.github/ci.toml" in lines["reason"]
    assert "full gate" in lines["reason"]
    # A `before` off the pushed commit's first-parent chain reads nothing.
    elsewhere = git(repo, "rev-parse", "HEAD^1")
    git(repo, "checkout", "-q", "-b", "other", before)
    commit_file(repo, "other.txt", "Elsewhere")
    lone = git(repo, "rev-parse", "HEAD")
    git(repo, "checkout", "-q", "-")
    assert scope.push_base(repo, lone) == ("", scope.NOT_BEFORE)
    assert scope.push_base(repo, elsewhere) == ("HEAD^1", "")
    assert scope.push_base(repo, before) == (before, "")


def test_a_push_of_one_commit_reads_the_setting_before_it(
    repo: Path, tmp_path: Path
) -> None:
    before = two_commits_on_main(repo)
    # The same tree, pushed as the second commit alone: main already held the
    # first, so HEAD^1 is the commit main pointed at.
    result = run_decide(
        repo,
        tmp_path,
        steps=STEPS_TEXT,
        payload={"before": git(repo, "rev-parse", "HEAD^1")},
    )
    assert before != git(repo, "rev-parse", "HEAD^1")
    assert outputs(result)["lint"] == "lint-web"


def test_a_merge_commit_reads_the_setting_before_it(repo: Path, tmp_path: Path) -> None:
    proven = merge_changing_settings(repo, TRUST_TEXT, TRUST_TEXT + "# touched\n")
    before = git(repo, "rev-parse", "HEAD^1")
    lines = outputs(
        run_decide(repo, tmp_path, steps=STEPS_TEXT, payload={"before": before})
    )
    assert lines["lint"] == "lint-web"
    assert proven in lines["reason"]


@pytest.mark.parametrize("before", [None, "", ZEROS, 7, "not-a-commit"])
def test_a_push_without_a_usable_before_runs_the_full_gate(
    repo: Path, tmp_path: Path, before: object
) -> None:
    # A new branch has an all-zero `before`; a payload may also lack it.
    merge_changing_settings(repo, TRUST_TEXT, TRUST_TEXT + "# touched\n")
    payload = {} if before is None else {"before": before}
    lines = outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT, payload=payload))
    assert lines["lint"] == "lint"
    assert lines["agents"] == "agents-check"
    assert "before the push" in lines["reason"]
    assert "full gate" in lines["reason"]


def test_settings_names_a_path_within_the_commit(repo: Path, tmp_path: Path) -> None:
    merge_changing_settings(repo, FULL_TEXT, TRUST_TEXT, path="config/ci.toml")
    result = run_decide(
        repo, tmp_path, steps=STEPS_TEXT, settings=Path("config/ci.toml")
    )
    lines = outputs(result)
    assert lines["lint"] == "lint"
    assert "HEAD^1:config/ci.toml" in lines["reason"]
    assert 'main = "full"' in lines["reason"]
    # The default path holds nothing there, so the proof counts.
    assert outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT))["lint"] == "lint-web"


def test_the_full_note_names_the_file_that_was_read() -> None:
    messages = [("c1", f"Subject\n\nCI-Verified: {TREE} lint-py\n")]
    _, notes = scope.proof_for_event(
        "push", {}, messages, TREE, find_proof, scope.Settings("full", "/x.toml")
    )
    assert (
        notes[0] == '`/x.toml` sets main = "full": the push to main runs the full gate'
    )


def test_a_malformed_settings_file_at_the_first_parent_is_an_error(
    repo: Path, tmp_path: Path
) -> None:
    merge_changing_settings(repo, '[proof]\nmain = "maybe"\n', TRUST_TEXT)
    result = run_decide(repo, tmp_path, steps=STEPS_TEXT)
    assert result.returncode == 2
    assert "scope:" in result.stderr
    assert "HEAD^1:.github/ci.toml" in result.stderr
    assert "maybe" in result.stderr


def test_a_pull_request_reads_the_settings_file_from_the_tree(
    repo: Path, tmp_path: Path
) -> None:
    commit_file(repo, "a.txt", "Add it")
    settings = tmp_path / "ci.toml"
    settings.write_text('[proof]\nmain = "maybe"\n', encoding="utf-8")
    result = run_decide(
        repo,
        tmp_path,
        steps=STEPS_TEXT,
        event="pull_request",
        payload=same_repository(),
        settings=settings,
    )
    assert result.returncode == 2
    assert str(settings) in result.stderr


SKIP_PROVEN_TEXT = '[proof]\nmain = "skip-proven"\n'


def merge_after_main_moved(
    repo: Path, settings: str | None, branch_settings: str | None = None
) -> str:
    """Check out the merge of a branch whose head carries a proof for its own
    tree, into a main that holds `settings` in `.github/ci.toml` (None: no file)
    and moved after the branch was verified, so the proof names another tree.
    The branch sets the file to `branch_settings` when given. Returns the
    branch's head commit."""
    commit_file(repo, "base.txt", "Base")
    if settings is not None:
        commit_file(repo, ".github/ci.toml", "Set it", settings)
    git(repo, "checkout", "-q", "-b", "feature")
    if branch_settings is not None:
        commit_file(repo, ".github/ci.toml", "Change it", branch_settings)
    commit_file(repo, "feature.txt", "Add it\n\nCI-Verified: {tree} lint-py")
    head = git(repo, "rev-parse", "HEAD")
    git(repo, "checkout", "-q", "main")
    commit_file(repo, "other.txt", "Move main")
    git(repo, "merge", "-q", "--no-ff", "-m", "Merge the pull request", "feature")
    return head


def test_skip_proven_runs_nothing_for_a_merge_of_a_proven_head(
    repo: Path, tmp_path: Path
) -> None:
    head = merge_after_main_moved(repo, SKIP_PROVEN_TEXT)
    lines = outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT))
    assert lines["mode"] == "proven"
    assert (lines["setup"], lines["agents"]) == ("", "")
    assert all(lines[step] == "" for step in scope.STEPS)
    assert head[:12] in lines["reason"]
    assert 'main = "skip-proven"' in lines["reason"]


def test_skip_proven_plans_no_slow_job(repo: Path, tmp_path: Path) -> None:
    merge_after_main_moved(
        repo,
        SKIP_PROVEN_TEXT
        + '[jobs.images]\npaths = ["**"]\ntargets = ["images-check"]\n',
    )
    lines = outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT, subcommand="plan"))
    assert lines["mode"] == "proven"
    assert lines["job_images"] == ""
    assert lines["changed"] == ""


def test_skip_proven_without_a_proof_on_the_head_reads_it_as_trust(
    repo: Path, tmp_path: Path
) -> None:
    commit_file(repo, ".github/ci.toml", "Set it", SKIP_PROVEN_TEXT)
    git(repo, "checkout", "-q", "-b", "feature")
    commit_file(repo, "feature.txt", "Add it")
    git(repo, "checkout", "-q", "main")
    git(repo, "merge", "-q", "--no-ff", "-m", "Merge the pull request", "feature")
    lines = outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT))
    assert lines["mode"] == "full"
    assert lines["lint"] == "lint"


def test_skip_proven_needs_a_merge_commit(repo: Path, tmp_path: Path) -> None:
    # One pushed commit carrying a proof for another tree is no merged head.
    commit_file(repo, ".github/ci.toml", "Set it", SKIP_PROVEN_TEXT)
    commit_file(repo, "a.txt", f"Add it\n\nCI-Verified: {TREE} lint-py")
    lines = outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT))
    assert lines["mode"] == "full"
    assert lines["lint"] == "lint"


def test_a_merge_cannot_turn_skip_proven_on_for_itself(
    repo: Path, tmp_path: Path
) -> None:
    merge_after_main_moved(repo, TRUST_TEXT, SKIP_PROVEN_TEXT)
    lines = outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT))
    assert lines["mode"] == "full"
    assert lines["lint"] == "lint"


def test_skip_proven_counts_only_on_a_push() -> None:
    messages = [("c1", "Merge"), ("c2", f"Add it\n\nCI-Verified: {TREE} lint-py\n")]
    settings = scope.Settings(main="skip-proven")
    assert scope.proven_merge("push", messages, find_proof, settings) == "c2"
    for event in ("pull_request", "schedule", "workflow_dispatch"):
        assert scope.proven_merge(event, messages, find_proof, settings) == ""
    assert scope.proven_merge("push", messages, find_proof, scope.Settings()) == ""
    assert scope.proven_merge("push", messages[1:], find_proof, settings) == ""


def test_the_settings_file_is_held_to_its_format(tmp_path: Path) -> None:
    path = tmp_path / "ci.toml"
    for text, message in (
        ('[proof]\nmain = "maybe"\n', r"\[proof\] main.*'maybe'"),
        ("[proof]\nmain = true\n", r"\[proof\] main"),
        ('[proof]\nmian = "full"\n', "unknown key.*mian"),
        ('[other]\nmain = "full"\n', "unknown table.*other"),
        ('proof = "full"\n', r"\[proof\] must be a table"),
        ("[proof\n", "ci.toml"),
    ):
        path.write_text(text, encoding="utf-8")
        with pytest.raises(scope.ScopeError, match=message) as error:
            scope.load_settings(path)
        assert str(path) in str(error.value)


def test_the_settings_default_to_trust(tmp_path: Path) -> None:
    assert scope.load_settings(tmp_path / "missing.toml") == scope.Settings(
        main="trust"
    )
    assert scope.Settings() == scope.Settings(main="trust")
    path = tmp_path / "ci.toml"
    path.write_text("# nothing set\n[proof]\n", encoding="utf-8")
    assert scope.load_settings(path) == scope.Settings(main="trust")


def test_the_settings_file_of_the_repository_loads() -> None:
    # A repository generated from this one may choose either policy.
    settings = scope.load_settings(ROOT / ".github" / "ci.toml")
    assert settings.main in scope.MAIN_POLICIES


# --- the job table beside the proof setting ----------------------------------

JOBS_TEXT = """
[jobs.e2e]
paths = ["apps/**", "pnpm-lock.yaml"]
targets = ["test-e2e"]

[jobs.images]
paths = ["containers/**"]
targets = ["images-smoke"]

[narrow]
widen = []
"""


def test_the_job_table_is_read() -> None:
    config = scope.parse_config(TRUST_TEXT + JOBS_TEXT, "ci.toml")
    assert config.proof == scope.Settings(main="trust")
    assert config.jobs == {
        "e2e": scope.Job("e2e", ("apps/**", "pnpm-lock.yaml"), ("test-e2e",)),
        "images": scope.Job("images", ("containers/**",), ("images-smoke",)),
    }
    # Nothing set is no job, as a missing file is.
    assert scope.parse_config("", "ci.toml") == scope.Config()


def job(body: str, name: str = "e2e") -> str:
    return f"[jobs.{name}]\n{body}\n"


GOOD_JOB = 'paths = ["apps/**"]\ntargets = ["test-e2e"]\n'


@pytest.mark.parametrize(
    ("text", "message"),
    [
        # An unknown key, table or job shape.
        (job(GOOD_JOB + "fanout = true"), r"\[jobs\.e2e\]: unknown key.*fanout"),
        (job(GOOD_JOB, name="E2E"), r"\[jobs\.E2E\]: not a job name"),
        # A trailing newline would add a line to $GITHUB_OUTPUT.
        (job(GOOD_JOB, name='"e2e\\n"'), r"not a job name"),
        (
            job('paths = ["a"]\ntargets = ["test-e2e\\n"]'),
            r"\[jobs\.e2e\] targets: 'test-e2e\\n' is not a make target",
        ),
        ("jobs = 1\n", r"\[jobs\] must be a table"),
        ("[jobs]\ne2e = 1\n", r"\[jobs\.e2e\] must be a table"),
        ("[jobz.e2e]\n" + GOOD_JOB, r"unknown table\(s\) jobz"),
        # An empty or malformed list.
        (job('paths = []\ntargets = ["test-e2e"]'), r"\[jobs\.e2e\] paths"),
        (job('paths = ["apps/**"]\ntargets = []'), r"\[jobs\.e2e\] targets"),
        (job('targets = ["test-e2e"]'), r"\[jobs\.e2e\] paths"),
        (job('paths = ["apps/**"]'), r"\[jobs\.e2e\] targets"),
        (job('paths = "apps/**"\ntargets = ["test-e2e"]'), r"\[jobs\.e2e\] paths"),
        (job('paths = [""]\ntargets = ["test-e2e"]'), r"\[jobs\.e2e\] paths"),
        # A path no changed file can match, as `matches` reads it.
        *(
            (
                job(f'paths = ["{path}"]\ntargets = ["test-e2e"]'),
                rf"\[jobs\.e2e\] paths: '{re.escape(path)}' must be a plain path"
                rf" within the repository: {why}",
            )
            for path, why in (
                ("/apps/**", "it is absolute"),
                ("!apps/**", "a leading ! negates nothing"),
                ("../apps/**", "it climbs out of the repository"),
                ("..", "it climbs out of the repository"),
                ("./apps/**", "it is written 'apps/\\*\\*' in normal form"),
                ("apps/", "it is written 'apps' in normal form"),
                ("a//b", "it is written 'a/b' in normal form"),
                ("**/", r"it is written '\*\*' in normal form"),
                ("apps/./x", "it is written 'apps/x' in normal form"),
            )
        ),
        (job('paths = ["apps/**"]\ntargets = [1]'), r"\[jobs\.e2e\] targets"),
        # A bad target name, and a target named twice.
        (
            job('paths = ["a"]\ntargets = ["Test e2e"]'),
            r"\[jobs\.e2e\] targets.*'Test e2e'",
        ),
        (
            job('paths = ["a"]\ntargets = ["e2e", "e2e"]'),
            r"\[jobs\.e2e\] targets.*'e2e'.*twice",
        ),
        (
            job(GOOD_JOB) + job(GOOD_JOB, name="other"),
            r"\[jobs\.other\] targets.*'test-e2e'.*\[jobs\.e2e\]",
        ),
        *(
            (
                job(f'paths = ["a"]\ntargets = ["test-e2e", "{name}"]'),
                rf"\[jobs\.e2e\] targets: '{name}' is a gate aggregate; name its"
                " leaves",
            )
            for name in ("lint", "format-check", "typecheck", "test", "build", "check")
        ),
    ],
)
def test_the_job_table_is_strict(text: str, message: str) -> None:
    with pytest.raises(scope.ScopeError, match=message) as error:
        scope.parse_config(text + TRUST_TEXT, "ci.toml")
    # Every refusal names the file it read.
    assert str(error.value).startswith("ci.toml: ")


@pytest.mark.parametrize(
    ("text", "message"),
    [
        (job(GOOD_JOB + "fan_out = true"), r"\[jobs\.e2e\]: unknown key.*fan_out"),
        (
            job(GOOD_JOB + "local_default = false"),
            r"\[jobs\.e2e\]: unknown key.*local_default",
        ),
        ("[template.selections]\ndefaults = []\n", r"unknown table\(s\) template$"),
    ],
)
def test_a_job_takes_only_paths_and_targets(text: str, message: str) -> None:
    # A job names the paths that start it and the targets it runs; nothing
    # else, and no other table, tells the plan how to run one.
    with pytest.raises(scope.ScopeError, match=message) as error:
        scope.parse_config(text + TRUST_TEXT, "ci.toml")
    assert str(error.value).startswith("ci.toml: ")


def test_the_proof_setting_refuses_a_template_table_too() -> None:
    # The proof parser is as strict as parse_config about the file's tables.
    with pytest.raises(
        scope.ScopeError, match=r"^ci\.toml: unknown table\(s\) template$"
    ):
        scope.parse_proof(
            "[template.selections]\ndefaults = []\n" + TRUST_TEXT, "ci.toml"
        )


def test_the_proof_setting_is_still_read_alone(repo: Path, tmp_path: Path) -> None:
    path = tmp_path / "ci.toml"
    path.write_text(FULL_TEXT + JOBS_TEXT, encoding="utf-8")
    assert scope.load_settings(path) == scope.Settings(main="full")
    # A push still reads the setting from main before the merge, whose copy
    # has a job table too; the merged tree's "trust" decides nothing.
    merge_changing_settings(repo, FULL_TEXT + JOBS_TEXT, TRUST_TEXT + JOBS_TEXT)
    lines = outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT))
    assert lines["lint"] == "lint"
    assert 'main = "full"' in lines["reason"]
    assert "HEAD^1:.github/ci.toml" in lines["reason"]
    # The proof setting reads the same whatever job tables sit beside it.
    for text in (TRUST_TEXT, FULL_TEXT):
        alone = scope.parse_config(text, "ci.toml").proof
        assert scope.parse_config(text + JOBS_TEXT, "ci.toml").proof == alone


def test_a_push_reads_only_the_proof_setting_before_the_merge(
    repo: Path, tmp_path: Path
) -> None:
    # Main's copy holds a job table this parser refuses; the push reads nothing
    # from that copy but its [proof], so it still runs the full gate.
    stale = FULL_TEXT + job(GOOD_JOB + "fanout = true")
    with pytest.raises(scope.ScopeError, match="fanout"):
        scope.parse_config(stale, "ci.toml")
    assert scope.parse_proof(stale, "ci.toml") == scope.Settings(main="full")
    merge_changing_settings(repo, stale, TRUST_TEXT)
    lines = outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT))
    assert lines["lint"] == "lint"
    assert 'main = "full"' in lines["reason"]


def test_a_misspelled_table_before_the_merge_is_still_an_error(
    repo: Path, tmp_path: Path
) -> None:
    # A typo of [proof] would otherwise leave main at the default, "trust".
    merge_changing_settings(repo, '[proofs]\nmain = "full"\n', TRUST_TEXT)
    result = run_decide(repo, tmp_path, steps=STEPS_TEXT)
    assert result.returncode == 2
    assert "HEAD^1:.github/ci.toml" in result.stderr
    assert "unknown table(s) proofs" in result.stderr


# --- the scheduled run, the manual run and ci:full ignore the proof ----------


def run_unproven_event(repo: Path, tmp_path: Path, event: str) -> dict[str, str]:
    """`decide` for `event` in a checkout whose merge commit carries a proof."""
    merge_of_a_proven_branch(repo, main_moves=False)
    return outputs(run_decide(repo, tmp_path, steps=STEPS_TEXT, event=event))


def test_a_scheduled_run_ignores_the_proof(repo: Path, tmp_path: Path) -> None:
    lines = run_unproven_event(repo, tmp_path, "schedule")
    assert (lines["setup"], lines["agents"], lines["lint"]) == (
        "true",
        "agents-check",
        "lint",
    )
    assert lines["build"] == "build"
    assert "a schedule event counts no proof" in lines["reason"]


def test_a_manual_run_ignores_the_proof(repo: Path, tmp_path: Path) -> None:
    lines = run_unproven_event(repo, tmp_path, "workflow_dispatch")
    assert (lines["setup"], lines["agents"], lines["lint"]) == (
        "true",
        "agents-check",
        "lint",
    )
    assert lines["build"] == "build"
    # The summary escapes the underscore in the event's name.
    assert "event counts no proof" in lines["reason"]


def labeled(*labels: str, draft: bool = False) -> dict[str, object]:
    payload = same_repository()
    payload["pull_request"] = {
        **payload["pull_request"],  # type: ignore[dict-item]
        "draft": draft,
        "labels": [{"name": name} for name in labels],
    }
    return payload


@pytest.mark.parametrize("draft", [False, True])
def test_ci_full_ignores_the_proof(repo: Path, tmp_path: Path, draft: bool) -> None:
    merge_of_a_proven_branch(repo, main_moves=False)
    lines = outputs(
        run_decide(
            repo,
            tmp_path,
            steps=STEPS_TEXT,
            event="pull_request",
            payload=labeled("ci:full", draft=draft),
        )
    )
    # The proof names lint-py; ci:full runs the lint target whole.
    assert (lines["setup"], lines["agents"], lines["lint"]) == (
        "true",
        "agents-check",
        "lint",
    )
    assert lines["mode"] == "full"
    assert "ci:full ignores the proof" in lines["reason"]


def test_ci_full_names_the_proof_it_did_not_count() -> None:
    messages = [("c1", f"Subject\n\nCI-Verified: {TREE} lint-py\n")]
    proof, notes = scope.proof_for_event(
        "pull_request", labeled("ci:full"), messages, TREE, find_proof
    )
    assert proof is None
    assert notes[0] == "ci:full ignores the proof"
    assert any("lint-py" in note for note in notes[1:])


def test_a_pull_request_without_ci_full_keeps_its_proof() -> None:
    messages = [("c1", f"Subject\n\nCI-Verified: {TREE} lint-py\n")]
    proof, notes = scope.proof_for_event(
        "pull_request", labeled("ci:python", "ci:docs"), messages, TREE, find_proof
    )
    assert proof == Proof(TREE, ("lint-py",))
    assert notes == []


# --- the slow jobs' plan ----------------------------------------------------

JOBS = scope.parse_config(JOBS_TEXT, "ci.toml").jobs
EVERY_JOB = {"e2e": ("test-e2e",), "images": ("images-smoke",)}
NO_JOB: dict[str, tuple[str, ...]] = {"e2e": (), "images": ()}


def plan(
    *labels: str,
    files: list[str] | None = None,
    draft: bool = False,
    proof: Proof | None = None,
) -> dict[str, tuple[str, ...]]:
    """The slow jobs' plan for a pull request with `labels`."""
    return scope.plan_jobs(
        "pull_request", pull_request(*labels, draft=draft), files, JOBS, proof=proof
    )


def test_a_docs_change_starts_no_slow_job() -> None:
    assert plan(files=["docs/development/ci.md"]) == NO_JOB


SETTINGS_TEXT = """\
# The slow jobs.
[jobs.images]
paths = [".github/ci.toml"]
targets = ["images-smoke"]
"""


def test_a_comment_edit_to_the_settings_is_no_change_for_a_slow_job() -> None:
    edited = SETTINGS_TEXT.replace("# The slow jobs.", "# The slow jobs, by name.")
    edited = edited.replace("paths = [", "paths = [  ")
    files = ["docs/development/ci.md", ".github/ci.toml"]
    assert scope.job_changes(files, SETTINGS_TEXT, edited) == ["docs/development/ci.md"]


@pytest.mark.parametrize(
    ("before", "after"),
    [
        (SETTINGS_TEXT, SETTINGS_TEXT.replace("images-smoke", "images-scan")),
        (None, SETTINGS_TEXT),
        (SETTINGS_TEXT, None),
        (SETTINGS_TEXT, "[jobs.images\n"),
        ("[jobs.images\n", "[jobs.images\n"),
    ],
)
def test_a_settings_change_or_an_unreadable_side_counts_for_a_slow_job(
    before: str | None, after: str | None
) -> None:
    files = [".github/ci.toml", "docs/development/ci.md"]
    assert scope.job_changes(files, before, after) == files


def test_the_settings_text_is_read_only_when_the_file_changed() -> None:
    files = ["docs/development/ci.md"]
    assert scope.job_changes(files, SETTINGS_TEXT, SETTINGS_TEXT) == files


def test_the_weekly_run_starts_every_slow_job() -> None:
    # A scheduled run changes no file, and still runs every target.
    assert scope.plan_jobs("schedule", {}, [], JOBS) == EVERY_JOB


def test_a_draft_starts_no_slow_job() -> None:
    assert plan(files=["apps/web/src/main.ts"], draft=True) == NO_JOB
    # The draft rule comes before the one for unknown changed files.
    assert plan(files=None, draft=True) == NO_JOB


def test_a_manual_run_starts_every_slow_job() -> None:
    assert scope.plan_jobs("workflow_dispatch", {}, [], JOBS) == EVERY_JOB


def test_ci_skip_starts_no_slow_job_whatever_else_it_carries() -> None:
    assert plan("ci:skip", "ci:full", files=["apps/web/src/main.ts"]) == NO_JOB
    assert plan("ci:skip", files=None) == NO_JOB


@pytest.mark.parametrize("draft", [False, True])
def test_ci_full_starts_every_slow_job(draft: bool) -> None:
    assert plan("ci:full", files=["docs/development/ci.md"], draft=draft) == EVERY_JOB


@pytest.mark.parametrize("event", ["pull_request", "push"])
def test_a_job_starts_when_a_changed_file_is_under_its_paths(event: str) -> None:
    payload = pull_request() if event == "pull_request" else {}
    files = ["docs/development/ci.md", "pnpm-lock.yaml"]
    assert scope.plan_jobs(event, payload, files, JOBS) == {
        "e2e": ("test-e2e",),
        "images": (),
    }
    files = ["containers/app.Dockerfile"]
    assert scope.plan_jobs(event, payload, files, JOBS) == {
        "e2e": (),
        "images": ("images-smoke",),
    }


def test_an_area_label_narrows_no_slow_job() -> None:
    # A label narrows the gate only; the job runs by its own paths, neither
    # fewer nor more.
    assert plan("ci:docs", files=["apps/web/src/main.ts"]) == {
        "e2e": ("test-e2e",),
        "images": (),
    }


@pytest.mark.parametrize("event", ["pull_request", "push"])
def test_unknown_changed_files_start_every_slow_job(event: str) -> None:
    payload = pull_request() if event == "pull_request" else {}
    assert scope.plan_jobs(event, payload, None, JOBS) == EVERY_JOB


def test_any_other_event_starts_every_slow_job() -> None:
    # As the gate runs in full for it: an event added later fails closed.
    assert scope.plan_jobs("merge_group", {}, [], JOBS) == EVERY_JOB


def test_no_job_plans_nothing() -> None:
    assert scope.plan_jobs("schedule", {}, [], {}) == {}


def test_a_pull_request_event_without_its_object_is_an_error() -> None:
    with pytest.raises(scope.ScopeError, match="without a pull_request object"):
        scope.plan_jobs("pull_request", {}, [], JOBS)


E2E_PROOF = Proof(TREE, ("lint-py", "test-e2e"))
APPS = ["apps/web/src/main.ts", "containers/app.Dockerfile"]


@pytest.mark.parametrize("event", ["pull_request", "push"])
def test_a_proof_drops_the_slow_targets_it_names(event: str) -> None:
    payload = pull_request() if event == "pull_request" else {}
    # A job whose every target is proven is not started; the others run.
    assert scope.plan_jobs(event, payload, APPS, JOBS, proof=E2E_PROOF) == {
        "e2e": (),
        "images": ("images-smoke",),
    }
    # Unknown changed files name every job, and the proof still drops its own.
    assert scope.plan_jobs(event, payload, None, JOBS, proof=E2E_PROOF) == {
        "e2e": (),
        "images": ("images-smoke",),
    }


def test_a_proof_leaves_the_targets_it_does_not_name() -> None:
    jobs = {
        "images": scope.Job("images", ("containers/**",), ("images", "images-smoke"))
    }
    proof = Proof(TREE, ("images-smoke",))
    assert scope.plan_jobs("push", {}, APPS, jobs, proof=proof) == {
        "images": ("images",)
    }


def test_a_proof_of_gate_leaves_only_changes_no_slow_job() -> None:
    assert plan(files=APPS, proof=Proof(TREE, ("lint-py", "test-py"))) == EVERY_JOB


def test_no_proof_changes_nothing() -> None:
    assert plan(files=APPS, proof=None) == plan(files=APPS) == EVERY_JOB


def test_a_full_run_ignores_the_proof_for_slow_jobs() -> None:
    # Even a caller that passes a proof cannot skip a full run's targets.
    proof = Proof(TREE, ("test-e2e", "images-smoke"))
    assert plan("ci:full", files=APPS, proof=proof) == EVERY_JOB
    assert plan("ci:full", files=APPS, draft=True, proof=proof) == EVERY_JOB
    for event in ("schedule", "workflow_dispatch", "merge_group"):
        assert scope.plan_jobs(event, {}, [], JOBS, proof=proof) == EVERY_JOB


def test_the_skip_and_draft_rules_name_nothing_whatever_the_proof() -> None:
    assert plan("ci:skip", files=APPS, proof=E2E_PROOF) == NO_JOB
    assert plan(files=APPS, draft=True, proof=E2E_PROOF) == NO_JOB


# --- the plan command: the gate's outputs and each slow job's ---------------


def test_a_push_lists_its_changed_files(repo: Path, tmp_path: Path) -> None:
    commit_file(repo, ".github/ci.toml", "Set it", TRUST_TEXT + JOBS_TEXT)
    before = git(repo, "rev-parse", "HEAD")
    commit_file(repo, "apps/web/src/main.ts", "Change the app")
    pushed = {"before": before}
    assert scope.changed_files("push", pushed, repo) == ["apps/web/src/main.ts"]
    lines = outputs(run_decide(repo, tmp_path, steps=None, subcommand="plan"))
    assert (lines["job_e2e"], lines["job_images"]) == ("test-e2e", "")
    # A push that changes only the documentation starts no slow job.
    commit_file(repo, "docs/development/ci.md", "Document it")
    pushed = {"before": git(repo, "rev-parse", "HEAD^1")}
    assert scope.changed_files("push", pushed, repo) == ["docs/development/ci.md"]
    lines = outputs(run_decide(repo, tmp_path, steps=None, subcommand="plan"))
    assert (lines["job_e2e"], lines["job_images"]) == ("", "")
    # A scheduled run lists none: it runs every job whatever changed.
    assert scope.changed_files("schedule", {}, repo) == []


def test_a_rebase_push_counts_its_changes_unknown(repo: Path, tmp_path: Path) -> None:
    commit_file(repo, ".github/ci.toml", "Set it", TRUST_TEXT + JOBS_TEXT)
    before = git(repo, "rev-parse", "HEAD")
    commit_file(repo, "apps/web/src/main.ts", "Change the app")
    commit_file(repo, "docs/development/ci.md", "Document it")
    # HEAD^1 is the first pushed commit: its diff alone would miss the app, so
    # the push is listed against `before`, on its first-parent chain.
    assert git(repo, "rev-parse", "HEAD^1") != before
    assert scope.changed_files("push", {"before": before}, repo) == [
        "apps/web/src/main.ts",
        "docs/development/ci.md",
    ]
    payloads: list[dict[str, object]] = [
        {},
        {"before": ZEROS},
        {"before": 7},
    ]
    for payload in payloads:
        assert scope.changed_files("push", payload, repo) is None
        lines = outputs(
            run_decide(repo, tmp_path, steps=None, payload=payload, subcommand="plan")
        )
        assert (lines["job_e2e"], lines["job_images"]) == ("test-e2e", "images-smoke")
    # A pushed commit with no first parent has nothing to compare against.
    git(repo, "checkout", "-q", "--orphan", "lone")
    commit_file(repo, "docs/other.md", "Start over")
    assert scope.changed_files("push", {"before": ZEROS}, repo) is None


def merge_of_an_apps_change(
    repo: Path,
    settings: str,
    *,
    proof: str | None,
    main_moves: bool = False,
    merged: str | None = None,
) -> str:
    """Check out the merge of a branch that changes the app into a main whose
    `.github/ci.toml` holds `settings` and the job table; the branch sets the
    proof setting to `merged` first, when given and different, and its last
    commit carries a proof for its own tree naming `proof`, unless that is None."""
    commit_file(repo, ".github/ci.toml", "Set it", settings + JOBS_TEXT)
    git(repo, "checkout", "-q", "-b", "feature")
    if merged is not None and merged != settings:
        commit_file(repo, ".github/ci.toml", "Change it", merged + JOBS_TEXT)
    trailer = "" if proof is None else f"\n\nCI-Verified: {{tree}} {proof}"
    proven = commit_file(repo, "apps/web/src/main.ts", "Change the app" + trailer)
    git(repo, "checkout", "-q", "main")
    if main_moves:
        commit_file(repo, "other.txt", "Move main")
    git(repo, "merge", "-q", "--no-ff", "-m", "Merge the pull request", "feature")
    return proven


LISTED = 'changed=["apps/web/src/main.ts"]\n'


@pytest.mark.parametrize(
    ("event", "payload", "jobs", "listed"),
    [
        ("push", None, "job_e2e=test-e2e\njob_images=\n", LISTED),
        ("pull_request", labeled(), "job_e2e=test-e2e\njob_images=\n", LISTED),
        ("pull_request", labeled(draft=True), "job_e2e=\njob_images=\n", LISTED),
        ("pull_request", labeled("ci:skip"), "job_e2e=\njob_images=\n", LISTED),
        (
            "pull_request",
            labeled("ci:full"),
            "job_e2e=test-e2e\njob_images=images-smoke\n",
            "changed=\n",
        ),
        ("schedule", {}, "job_e2e=test-e2e\njob_images=images-smoke\n", "changed=\n"),
    ],
)
def test_plan_prints_the_gate_and_job_outputs(
    repo: Path,
    tmp_path: Path,
    event: str,
    payload: dict[str, object] | None,
    jobs: str,
    listed: str,
) -> None:
    merge_of_an_apps_change(repo, TRUST_TEXT, proof=None)
    gate, planned = (
        run_decide(
            repo,
            tmp_path,
            steps=STEPS_TEXT,
            event=event,
            payload=payload,
            subcommand=subcommand,
        )
        for subcommand in ("decide", "plan")
    )
    outputs(gate)
    outputs(planned)
    # The gate's lines exactly as `decide` prints them, then one line per job, then
    # the changed files.
    assert planned.stdout == gate.stdout + jobs + listed


@pytest.mark.parametrize(
    ("settings", "main_moves", "event", "payload", "counts"),
    [
        (TRUST_TEXT, False, "pull_request", labeled(), True),
        (TRUST_TEXT, False, "pull_request", same_repository(head="fork/r"), False),
        (TRUST_TEXT, True, "pull_request", labeled(), False),
        (TRUST_TEXT, False, "pull_request", labeled("ci:full"), False),
        (TRUST_TEXT, False, "push", None, True),
        (FULL_TEXT, False, "push", None, False),
    ],
    ids=["same-repository", "fork", "another-tree", "ci-full", "trust", "full"],
)
def test_plan_gives_the_gate_and_the_jobs_one_proof(
    repo: Path,
    tmp_path: Path,
    settings: str,
    main_moves: bool,
    event: str,
    payload: dict[str, object] | None,
    counts: bool,
) -> None:
    # The merged tree trusts the proof; only the setting before it may not.
    merge_of_an_apps_change(
        repo,
        settings,
        proof="lint-py test-e2e",
        main_moves=main_moves,
        merged=TRUST_TEXT,
    )
    lines = outputs(
        run_decide(
            repo,
            tmp_path,
            steps=STEPS_TEXT,
            event=event,
            payload=payload,
            subcommand="plan",
        )
    )
    # Where the proof counts, it skips its gate leaf and the e2e job alike;
    # where it does not, both run in full.
    if counts:
        assert (lines["lint"], lines["job_e2e"]) == ("lint-web", "")
    else:
        assert (lines["lint"], lines["job_e2e"]) == ("lint", "test-e2e")
    # The images job's paths are untouched; only ci:full names it.
    full_run = "ci:full" in json.dumps(payload)
    assert lines["job_images"] == ("images-smoke" if full_run else "")


def test_a_failed_plan_prints_nothing(repo: Path, tmp_path: Path) -> None:
    commit_file(repo, "base.txt", "Base")
    commit_file(
        repo, ".github/ci.toml", "Set it", TRUST_TEXT + job(GOOD_JOB + "fanout = 1")
    )
    # A malformed job table in the tree under test fails the plan, on a push
    # too, where `decide` reads only the proof setting from before the merge.
    for steps in (None, STEPS_TEXT):
        result = run_decide(repo, tmp_path, steps=steps, subcommand="plan")
        assert result.returncode == 2
        assert result.stderr.startswith("scope: ")
        assert "[jobs.e2e]" in result.stderr
        assert "fanout" in result.stderr
        assert result.stdout == ""
    commit_file(repo, ".github/ci.toml", "Fix it", TRUST_TEXT + JOBS_TEXT)
    # A pull request event without its object, and a payload that is not one.
    for event, payload in (("pull_request", {}), ("push", ["not an object"])):
        result = run_decide(
            repo,
            tmp_path,
            steps=STEPS_TEXT,
            event=event,
            payload=payload,  # type: ignore[arg-type]  # a list, on purpose
            subcommand="plan",
        )
        assert result.returncode == 2
        assert result.stderr.startswith("scope: ")
        assert result.stdout == ""


def test_a_first_parent_reason_names_what_cannot_be_read(repo: Path) -> None:
    commit_file(repo, "base.txt", "Base")
    alone = scope.settings_before_merge(repo, before=ZEROS)
    assert (alone.main, alone.reason) == (
        "full",
        "the pushed commit has no first parent in this checkout, so there is no"
        " setting to read",
    )
    commit_file(repo, "a.txt", "Add it")
    moved = scope.settings_before_merge(repo, before=ZEROS)
    assert (moved.main, moved.reason) == (
        "full",
        f"{scope.NOT_BEFORE}, so the setting cannot be read from before it",
    )


def test_a_pull_request_without_a_base_counts_its_changes_unknown(
    repo: Path, tmp_path: Path
) -> None:
    # A merge commit with no first parent to compare against lists nothing.
    commit_file(repo, ".github/ci.toml", "Set it", TRUST_TEXT + JOBS_TEXT)
    assert scope.changed_files("pull_request", labeled(), repo) is None
    lines = outputs(
        run_decide(
            repo,
            tmp_path,
            steps=STEPS_TEXT,
            event="pull_request",
            payload=labeled(),
            subcommand="plan",
        )
    )
    assert (lines["job_e2e"], lines["job_images"]) == ("test-e2e", "images-smoke")


UNDECODABLE = os.fsdecode(b"apps/caf\xe9.ts")


def test_a_file_name_that_is_not_utf8_is_listed_replaced(
    repo: Path, tmp_path: Path
) -> None:
    commit_file(repo, ".github/ci.toml", "Set it", TRUST_TEXT + JOBS_TEXT)
    commit_file(repo, UNDECODABLE, "Add an undecodable name", "x")
    replaced = ["apps/caf\ufffd.ts"]
    pushed = {"before": git(repo, "rev-parse", "HEAD^1")}
    assert scope.changed_files("push", pushed, repo) == replaced
    for subcommand in ("decide", "plan"):
        lines = outputs(
            run_decide(repo, tmp_path, steps=STEPS_TEXT, subcommand=subcommand)
        )
    # The replaced name is still under apps/, so the e2e job runs.
    assert (lines["job_e2e"], lines["job_images"]) == ("test-e2e", "")
    # The same file in a pull request's merge commit.
    git(repo, "checkout", "-q", "-b", "feature", "HEAD^1")
    commit_file(repo, os.fsdecode(b"docs/caf\xe9.md"), "Add another", "x")
    git(repo, "checkout", "-q", "main")
    git(repo, "merge", "-q", "--no-ff", "-m", "Merge the pull request", "feature")
    assert scope.changed_files("pull_request", labeled(), repo) == ["docs/caf\ufffd.md"]
    for subcommand in ("decide", "plan"):
        lines = outputs(
            run_decide(
                repo,
                tmp_path,
                steps=STEPS_TEXT,
                event="pull_request",
                payload=labeled(),
                subcommand=subcommand,
            )
        )
    assert (lines["job_e2e"], lines["job_images"]) == ("", "")


def test_plan_prints_the_jobs_in_table_order(repo: Path, tmp_path: Path) -> None:
    images_first = (
        '[jobs.images]\npaths = ["containers/**"]\ntargets = ["images-smoke"]\n'
        '[jobs.e2e]\npaths = ["apps/**"]\ntargets = ["test-e2e"]\n'
    )
    commit_file(repo, ".github/ci.toml", "Set it", TRUST_TEXT + images_first)
    commit_file(repo, "apps/web/src/main.ts", "Change the app")
    result = run_decide(repo, tmp_path, steps=None, subcommand="plan")
    outputs(result)
    assert result.stdout.splitlines()[-3:-1] == ["job_images=", "job_e2e=test-e2e"]


def test_plan_prints_a_narrowed_gate_as_decide_does(repo: Path, tmp_path: Path) -> None:
    scopes = tmp_path / "scopes.toml"
    scopes.write_text(
        '[always]\nlint = ["lint-shell"]\n'
        '[areas.web]\ndescription = "the web"\npaths = ["apps/**"]\n'
        'lint = ["lint-web"]\ntest = ["test-web"]\n',
        encoding="utf-8",
    )
    merge_of_an_apps_change(repo, TRUST_TEXT, proof=None)
    gate, planned = (
        run_decide(
            repo,
            tmp_path,
            steps=STEPS_TEXT,
            event="pull_request",
            payload=labeled("ci:web"),
            subcommand=subcommand,
            scopes=scopes,
        )
        for subcommand in ("decide", "plan")
    )
    lines = outputs(gate)
    assert (lines["mode"], lines["areas"], lines["lint"]) == (
        "narrowed",
        "web",
        "lint-shell lint-web",
    )
    # An area label narrows the gate, never the e2e job.
    assert planned.stdout == gate.stdout + "job_e2e=test-e2e\njob_images=\n" + LISTED


# --- the plan command's changed files ---------------------------------------

NARROW = scope.Narrow(widen=(".ruff.toml", ".github/**"), max_files=3)


def changed(
    *labels: str,
    files: list[str] | None,
    draft: bool = False,
    event: str = "pull_request",
    narrow: scope.Narrow | None = NARROW,
) -> str:
    return scope.changed_output(
        event, pull_request(*labels, draft=draft), files, narrow
    )


def test_changed_lists_a_pull_requests_files() -> None:
    assert changed(files=["tools/ci/scope.py"]) == '["tools/ci/scope.py"]'
    # One line of JSON, in order, with nothing around it.
    assert changed(files=["b.py", "a.py"]) == '["a.py","b.py"]'
    # A path outside ASCII is escaped, so the value never needs a re-encoding.
    assert changed(files=["docs/é.md"]) == '["docs/\\u00e9.md"]'


def test_a_draft_is_narrowed_too() -> None:
    assert changed(files=["tools/ci/scope.py"], draft=True) == '["tools/ci/scope.py"]'


def test_changed_lists_a_pushs_files() -> None:
    # A push's files are its diff against main before the push; changed_files
    # gives None, the whole tree, when that parent is not known.
    assert changed(files=["native/a.cpp"], event="push") == '["native/a.cpp"]'
    assert changed(files=None, event="push") == ""
    assert changed(files=["a.py", ".ruff.toml"], event="push") == ""
    assert changed(files=["a", "b", "c", "d"], event="push") == ""


@pytest.mark.parametrize("event", ["schedule", "workflow_dispatch"])
def test_changed_is_empty_on_a_schedule_manual_and_full(event: str) -> None:
    assert changed(files=["tools/ci/scope.py"], event=event) == ""
    # The label asks for the whole gate, a draft's included; the list cannot
    # be read at all when git could not produce it.
    assert changed("ci:full", files=["tools/ci/scope.py"]) == ""
    assert changed("ci:full", files=["tools/ci/scope.py"], draft=True) == ""
    assert changed(files=None) == ""


def test_a_narrow_widen_path_empties_changed() -> None:
    assert changed(files=["a.py", ".ruff.toml"]) == ""
    assert changed(files=["a.py", ".github/workflows/ci.yml"]) == ""
    assert changed(files=["a.py", "sub/.ruff.toml"]) != ""
    # With no widen path, no file widens the run.
    assert changed(files=[".ruff.toml"], narrow=scope.Narrow(max_files=3)) != ""


def test_changed_is_empty_past_max_files() -> None:
    assert changed(files=["a", "b", "c"]) == '["a","b","c"]'
    assert changed(files=["a", "b", "c", "d"]) == ""
    # A file's two names, as a rename lists them, count as two.
    assert changed(files=["a", "b"], narrow=scope.Narrow(max_files=1)) == ""


def test_a_missing_narrow_table_never_narrows() -> None:
    assert changed(files=["a.py"], narrow=None) == ""
    # An empty `widen` is the explicit opt-in to narrowing with no widening path.
    assert changed(files=["a.py"], narrow=scope.Narrow()) == '["a.py"]'


@pytest.mark.parametrize(
    "name",
    [
        "a\nb.py",
        "a\tb.py",
        "a\rb.py",
        "a\x00b",
        "a\x7fb",
        # C1 controls, NEL above all: `str.splitlines` and some shells break on it.
        "a\x85b.py",
        # A name that was not UTF-8 is listed with U+FFFD, which is not its path.
        "a\ufffdb.py",
        # Line and paragraph separators (Zl, Zp) and a backslash: the linters'
        # reader refuses each, so a list holding one would fail the lint.
        "a\u2028b.py",
        "a\u2029b.py",
        "a\\b.py",
    ],
)
def test_a_control_character_empties_changed(name: str) -> None:
    assert changed(files=["fine.py", name]) == ""


def test_a_non_ascii_name_is_escaped_in_the_value() -> None:
    value = changed(files=["caf\u00e9.py"])
    assert value == '["caf\\u00e9.py"]'
    assert value.isascii()
    assert len(value.splitlines()) == 1


def test_changed_is_empty_past_the_byte_cap() -> None:
    # Escaped, each of these paths takes six bytes a character, so the list is
    # past the cap while there are far fewer files than `max_files`.
    names = [f"docs/{index:03}-" + "é" * 60 + ".md" for index in range(200)]
    wide = scope.Narrow(max_files=500)
    assert changed(files=names, narrow=wide) == ""
    assert len(json.dumps(names, separators=(",", ":"))) > scope.MAX_CHANGED_BYTES
    # Under the cap the list is the whole value.
    value = changed(files=names[:20], narrow=wide)
    assert json.loads(value) == sorted(names[:20])
    assert len(value.encode()) <= scope.MAX_CHANGED_BYTES


def test_the_command_line_prints_changed_last(repo: Path, tmp_path: Path) -> None:
    merge_of_a_proven_branch(repo, main_moves=False)
    # Without a `[narrow]` table nothing is narrowed; the file is untracked, so
    # the merge's diff is still the branch's.
    (repo / ".github").mkdir()
    (repo / ".github" / "ci.toml").write_text(
        "[narrow]\nwiden = []\n", encoding="utf-8"
    )
    payload = same_repository()
    lines = run_decide(
        repo,
        tmp_path,
        steps=None,
        event="pull_request",
        payload=payload,
        subcommand="plan",
    )
    assert outputs(lines)["changed"] == '["feature.txt"]'
    assert lines.stdout.splitlines()[-1] == 'changed=["feature.txt"]'
    # `decide` prints the gate alone.
    decided = run_decide(
        repo, tmp_path, steps=None, event="pull_request", payload=payload
    )
    assert "changed" not in outputs(decided)
    # A file name with a newline cannot be one line of the output, so the
    # list is empty and the output stays one `key=value` per line.
    git(repo, "checkout", "-q", "-b", "odd", "main~1")
    commit_file(repo, "odd\nname.txt", "Add an odd name")
    git(repo, "checkout", "-q", "main")
    git(repo, "merge", "-q", "--no-ff", "-m", "Merge odd", "odd")
    assert (
        outputs(
            run_decide(
                repo,
                tmp_path,
                steps=None,
                event="pull_request",
                payload=payload,
                subcommand="plan",
            )
        )["changed"]
        == ""
    )
    # The push of that merge has the same name in its diff, so it lists
    # nothing either.
    pushed = run_decide(repo, tmp_path, steps=None, subcommand="plan")
    assert outputs(pushed)["changed"] == ""


def test_a_name_that_is_not_utf8_empties_changed(repo: Path, tmp_path: Path) -> None:
    merge_of_a_proven_branch(repo, main_moves=False)
    (repo / ".github").mkdir()
    (repo / ".github" / "ci.toml").write_text(
        "[narrow]\nwiden = []\n", encoding="utf-8"
    )
    git(repo, "checkout", "-q", "-b", "odd", "main~1")
    # The surrogate escape is the byte 0xff in the name, which git stores as is.
    commit_file(repo, "odd\udcff.txt", "Add a name that is not UTF-8", "odd")
    git(repo, "checkout", "-q", "main")
    git(repo, "merge", "-q", "--no-ff", "-m", "Merge odd", "odd")
    assert "odd\ufffd.txt" in (scope.changed_files("pull_request", {}, repo) or [])
    lines = run_decide(
        repo,
        tmp_path,
        steps=None,
        event="pull_request",
        payload=same_repository(),
        subcommand="plan",
    )
    assert outputs(lines)["changed"] == ""


@pytest.mark.parametrize(
    ("text", "message"),
    [
        ("[narrow]\nwiden = []\nmax_file = 5\n", r"\[narrow\]: unknown key.*max_file"),
        ("[narrow]\nextra = 1\n", r"\[narrow\]: unknown key.*extra"),
        ('narrow = "x"\n', r"\[narrow\] must be a table"),
        ('[narrow]\nwiden = ".ruff.toml"\n', r"\[narrow\] widen must be a list"),
        ("[narrow]\nwiden = [1]\n", r"\[narrow\] widen must be a list"),
        ('[narrow]\nwiden = [""]\n', r"\[narrow\] widen must be a list"),
        ('[narrow]\nwiden = ["/etc"]\n', r"widen: '/etc'.*it is absolute"),
        ('[narrow]\nwiden = ["../x"]\n', r"widen: '../x'.*climbs out"),
        ("[narrow]\nmax_files = 0\n", r"\[narrow\] max_files must be a positive"),
        ("[narrow]\nmax_files = -1\n", r"\[narrow\] max_files must be a positive"),
        ("[narrow]\nmax_files = true\n", r"\[narrow\] max_files must be a positive"),
        ('[narrow]\nmax_files = "9"\n', r"\[narrow\] max_files must be a positive"),
        ("[narrow]\nmax_files = 1.5\n", r"\[narrow\] max_files must be a positive"),
    ],
)
def test_narrow_rejects_an_unknown_key(text: str, message: str) -> None:
    with pytest.raises(scope.ScopeError, match=message) as error:
        scope.parse_config(text, "ci.toml")
    # Every refusal names the file it read.
    assert str(error.value).startswith("ci.toml: ")


def test_the_narrow_table_is_read() -> None:
    config = scope.parse_config(
        '[narrow]\nwiden = ["Makefile", ".github/**"]\nmax_files = 50\n', "ci.toml"
    )
    assert config.narrow == scope.Narrow(("Makefile", ".github/**"), 50)
    # No table is the default cap and no widening path.
    assert scope.parse_config("[narrow]\n", "ci.toml").narrow == scope.Narrow((), 200)
    # No table means never narrow, which `widen = []` is not.
    assert scope.parse_config("", "ci.toml").narrow is None
    # A push reads the proof from before the merge and never looks inside it.
    assert scope.parse_proof('[narrow]\nmax_files = "x"\n', "ci.toml") == (
        scope.Settings(path="ci.toml")
    )


# --- the areas command: the labels a branch's changes fall under -------------

AREAS_SCOPES = """\
[widen]
paths = ["Makefile"]

[areas.python]
description = "the Python code"
paths = ["tools/**"]
lint = ["lint-py"]

[areas.docs]
description = "the documentation"
paths = ["docs/**"]
"""


def run_areas(
    repo: Path, tmp_path: Path, base: str = "main"
) -> subprocess.CompletedProcess[str]:
    """`python -m tools.ci.scope areas --base <base>` on the branch under test."""
    scopes = tmp_path / "ci-scopes.toml"
    scopes.write_text(AREAS_SCOPES, encoding="utf-8")
    return subprocess.run(
        [sys.executable, "-m", "tools.ci.scope", "--scopes", str(scopes)]
        + ["areas", f"--base={base}"],
        cwd=repo,
        env={**os.environ, "PYTHONPATH": str(ROOT)},
        capture_output=True,
        text=True,
        check=False,
    )


def test_areas_prints_the_docs_label(repo: Path, tmp_path: Path) -> None:
    commit_file(repo, "README.md", "Start")
    git(repo, "switch", "-q", "-c", "topic")
    commit_file(repo, "docs/development/ci.md", "Document it")
    result = run_areas(repo, tmp_path)
    assert (result.returncode, result.stdout) == (0, "ci:docs\n")
    # Every area a changed file falls under, in the scope file's order.
    commit_file(repo, "tools/ci/scope.py", "Change the tool")
    assert run_areas(repo, tmp_path).stdout == "ci:python\nci:docs\n"


def test_areas_says_a_widen_path_runs_the_full_gate(repo: Path, tmp_path: Path) -> None:
    commit_file(repo, "README.md", "Start")
    git(repo, "switch", "-q", "-c", "topic")
    commit_file(repo, "docs/development/ci.md", "Document it")
    commit_file(repo, "Makefile", "Change the build")
    result = run_areas(repo, tmp_path)
    assert result.returncode == 0
    assert result.stdout == "full gate: Makefile is under [widen]\n"
    # A file under no area runs the full gate as well, and names the file.
    git(repo, "reset", "-q", "--hard", "HEAD^1")
    commit_file(repo, "notes.txt", "Add a note")
    result = run_areas(repo, tmp_path)
    assert result.stdout == "full gate: notes.txt falls under no area\n"
    # A branch with no change says so; a base git cannot find is an error.
    git(repo, "switch", "-q", "main")
    assert run_areas(repo, tmp_path).stdout == "no files changed against main\n"
    # A base that reads as an option is refused before git sees it: as a
    # merge-base option it would answer for HEAD, with nothing changed.
    for base in ("--octopus", "--fork-point", ""):
        refused = run_areas(repo, tmp_path, base)
        assert refused.returncode == 2, base
        assert "--base expects a revision" in refused.stderr, base
    git(repo, "branch", "-q", "-m", "main", "other")
    missing = run_areas(repo, tmp_path)
    assert missing.returncode == 2
    assert missing.stderr.startswith("scope: ")


def test_gate_conditions_loads_a_valid_table() -> None:
    # Absent, or present and empty, is no narrowing.
    assert scope.parse_config("", "ci.toml").gate_conditions == {}
    assert scope.parse_config("[gate.conditions]\n", "ci.toml").gate_conditions == {}
    config = scope.parse_config(
        "[gate.conditions]\n"
        "lint = \"github.repository_owner == 'acme'\"\n"
        'agents = "true"\n',
        "ci.toml",
    )
    assert config.gate_conditions == {
        "lint": "github.repository_owner == 'acme'",
        "agents": "true",
    }
    # A push reads [proof] alone from main before the merge, whatever [gate] holds.
    stale = '[proof]\nmain = "full"\n[gate]\nextra = 1\n'
    assert scope.parse_proof(stale, "ci.toml") == scope.Settings(main="full")


def test_gate_conditions_rejects_an_unknown_key() -> None:
    for text, message in (
        (
            '[gate.conditions]\ne2e = "true"\n',
            r"\[gate\.conditions\]: unknown key.*e2e",
        ),
        (
            '[gate.conditions]\nLint = "true"\n',
            r"\[gate\.conditions\]: unknown key.*Lint",
        ),
        ("[gate]\nconditions = {}\nother = 1\n", r"\[gate\]: unknown key.*other"),
        ('gate = "x"\n', r"\[gate\] must be a table"),
        ('[gate]\nconditions = "x"\n', r"\[gate\.conditions\] must be a table"),
    ):
        with pytest.raises(scope.ScopeError, match=message) as error:
            scope.parse_config(text, "ci.toml")
        assert str(error.value).startswith("ci.toml: ")


def test_gate_conditions_rejects_an_empty_value() -> None:
    for text in (
        '[gate.conditions]\nlint = ""\n',
        '[gate.conditions]\nlint = "   "\n',
        "[gate.conditions]\nlint = 1\n",
        "[gate.conditions]\nlint = true\n",
        '[gate.conditions]\nlint = ["a"]\n',
        '[gate.conditions]\nlint = "a\\nb"\n',
        '[gate.conditions]\nlint = "a\\rb"\n',
    ):
        with pytest.raises(
            scope.ScopeError,
            match=r"\[gate\.conditions\] lint must be a non-empty single-line string",
        ):
            scope.parse_config(text, "ci.toml")


@pytest.mark.parametrize(
    "value",
    [
        # Unbalanced: `!= '' && (true) || (true)` runs the step when the plan
        # named nothing for it.
        "true) || (true",
        "(a",
        "a)",
        # A template makes the whole `if:` a string, which is always truthy.
        "${{ github.repository_owner == 'acme' }}",
        "a }} b",
        "x == '${{ y }}'",
        "x == 'a #b'",
        # An unclosed literal, and a comment YAML would cut the line at.
        "github.ref == 'main",
        "a #b",
        # A status function drops GitHub's implicit success() check.
        "always()",
        "!cancelled()",
        "failure() || x",
        "success()",
        # A control character the contract's tab-separated read would mangle.
        "\tx",
        "x\t",
    ],
)
def test_gate_conditions_rejects_a_value_that_could_loosen_the_gate(value: str) -> None:
    text = f'[gate.conditions]\nlint = "{value}"\n'
    with pytest.raises(scope.ScopeError, match=r"\[gate\.conditions\] lint"):
        scope.parse_config(text, "ci.toml")


def test_gate_conditions_accepts_a_narrowing_expression() -> None:
    text = (
        "[gate.conditions]\n"
        "lint = \"github.repository_owner == 'acme' && (github.ref != 'x' || true)\"\n"
        "test = \"contains(github.event.pull_request.labels.*.name, 'it''s')\"\n"
    )
    config = scope.parse_config(text, "ci.toml")
    assert config.gate_conditions["lint"].startswith("github.repository_owner")
    assert "it''s" in config.gate_conditions["test"]


def test_the_gate_conditions_command_prints_one_line_per_key(tmp_path: Path) -> None:
    settings = tmp_path / "ci.toml"

    def run() -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            [sys.executable, "-m", "tools.ci.scope", "--settings", str(settings)]
            + ["gate-conditions"],
            cwd=ROOT,
            capture_output=True,
            text=True,
            check=False,
        )

    # No file, and an empty table, print nothing.
    assert (run().returncode, run().stdout) == (0, "")
    settings.write_text("[gate.conditions]\n", encoding="utf-8")
    assert (run().returncode, run().stdout) == (0, "")
    settings.write_text(
        '[gate.conditions]\nlint = "a == \'b\'"\nsetup = "true"\n', encoding="utf-8"
    )
    result = run()
    assert (result.returncode, result.stdout) == (0, "lint\ta == 'b'\nsetup\ttrue\n")
    settings.write_text('[gate.conditions]\ne2e = "true"\n', encoding="utf-8")
    result = run()
    assert result.returncode == 2
    assert "unknown key" in result.stderr


# --- the weekly and the monthly scheduled run ---------------------------------

WEEKLY = "17 3 * * 0"
MONTHLY = "17 3 1 * *"
NOW_TEXT = "2026-11-08T03:17:00Z"
NOW = datetime(2026, 11, 8, 3, 17, tzinfo=UTC)
TWO_DAYS_OLD = datetime(2026, 11, 6, 3, 0, tzinfo=UTC)
TEN_DAYS_OLD = datetime(2026, 10, 29, 3, 0, tzinfo=UTC)
SCHEDULE_TEXT = (
    TRUST_TEXT
    + JOBS_TEXT.split("[narrow]")[0]
    + job('paths = ["Dockerfile"]\ntargets = ["dev-image-check"]', "dev-image")
    + f'\n[schedule]\nfull = "{MONTHLY}"\nweekly = ["images"]\n'
    + 'monthly = ["dev-image"]\n'
)
SCHEDULE = scope.parse_config(SCHEDULE_TEXT, "ci.toml").schedule
SCHEDULE_JOBS = scope.parse_config(SCHEDULE_TEXT, "ci.toml").jobs
EVERY_SCHEDULED = {
    "e2e": ("test-e2e",),
    "images": ("images-smoke",),
    "dev-image": ("dev-image-check",),
}


def cron(value: str | None) -> dict[str, object]:
    return {} if value is None else {"schedule": value}


@pytest.mark.parametrize(
    ("payload", "schedule", "committed", "expected"),
    [
        (cron(MONTHLY), SCHEDULE, TEN_DAYS_OLD, "full"),
        (cron(MONTHLY), SCHEDULE, TWO_DAYS_OLD, "full"),
        (cron(None), SCHEDULE, TEN_DAYS_OLD, "full"),
        (cron(WEEKLY), None, TEN_DAYS_OLD, "full"),
        (cron(WEEKLY), SCHEDULE, TWO_DAYS_OLD, "moved"),
        (cron(WEEKLY), SCHEDULE, TEN_DAYS_OLD, "quiet"),
        # Seven and a half days old is inside the window, which has a day of
        # slack for a cron GitHub starts late.
        (
            cron(WEEKLY),
            SCHEDULE,
            datetime(2026, 10, 31, 15, 17, tzinfo=UTC),
            "moved",
        ),
        # The boundary: a commit exactly eight days old did not move main.
        (
            cron(WEEKLY),
            SCHEDULE,
            datetime(2026, 10, 31, 3, 17, tzinfo=UTC),
            "quiet",
        ),
        (
            cron(WEEKLY),
            SCHEDULE,
            datetime(2026, 10, 31, 3, 18, tzinfo=UTC),
            "moved",
        ),
    ],
)
def test_scheduled_run_by_the_cron_and_the_tips_age(
    payload: dict[str, object],
    schedule: scope.Schedule | None,
    committed: datetime,
    expected: str,
) -> None:
    assert scope.scheduled_run(payload, schedule, committed, NOW) == expected


def test_decide_runs_nothing_on_a_quiet_scheduled_run() -> None:
    decision = scope.decide(
        "schedule", cron(WEEKLY), [], SCOPES, scheduled=scope.Scheduled("quiet")
    )
    assert decision.mode == "quiet"
    assert not any(decision.targets.values())
    assert decision.agents == ()
    assert not decision.setup


@pytest.mark.parametrize("run", ["full", "moved"])
def test_decide_runs_the_full_gate_on_a_full_or_moved_scheduled_run(run: str) -> None:
    decision = scope.decide(
        "schedule", cron(WEEKLY), [], SCOPES, scheduled=scope.Scheduled(run)
    )
    assert decision.mode == "full"
    assert decision.targets == FULL
    assert decision.setup


def test_plan_jobs_splits_the_slow_jobs_by_the_scheduled_run() -> None:
    def planned(run: str) -> dict[str, tuple[str, ...]]:
        return scope.plan_jobs(
            "schedule",
            cron(WEEKLY),
            [],
            SCHEDULE_JOBS,
            scheduled=scope.Scheduled(run, SCHEDULE),
        )

    assert planned("full") == EVERY_SCHEDULED
    assert planned("moved") == {**EVERY_SCHEDULED, "dev-image": ()}
    assert planned("quiet") == {"e2e": (), "images": ("images-smoke",), "dev-image": ()}


def scheduled_checkout(
    repo: Path, monkeypatch: pytest.MonkeyPatch, tip: datetime
) -> None:
    """A repository whose tip, committed at `tip`, carries a valid proof for its
    own tree naming every leaf, with the schedule table in `.github/ci.toml`."""
    monkeypatch.setenv("GIT_COMMITTER_DATE", tip.isoformat())
    commit_file(
        repo,
        ".github/ci.toml",
        f"Schedule it\n\nCI-Verified: {{tree}} {ALL_LEAVES}",
        SCHEDULE_TEXT,
    )


def run_plan(
    repo: Path, tmp_path: Path, run_cron: str | None, *, now: str | None = NOW_TEXT
) -> dict[str, str]:
    return outputs(
        run_decide(
            repo,
            tmp_path,
            steps=STEPS_TEXT,
            event="schedule",
            payload=cron(run_cron),
            subcommand="plan",
            extra=() if now is None else ("--now", now),
        )
    )


def test_the_monthly_cron_runs_everything(
    repo: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    scheduled_checkout(repo, monkeypatch, TEN_DAYS_OLD)
    lines = run_plan(repo, tmp_path, MONTHLY)
    assert lines["mode"] == "full"
    assert lines["setup"] == "true"
    assert lines["agents"] == "agents-check"
    assert lines["job_dev-image"] == "dev-image-check"
    assert lines["job_e2e"] == "test-e2e"
    assert "monthly" in lines["reason"]


def test_a_payload_without_a_cron_runs_everything(
    repo: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    scheduled_checkout(repo, monkeypatch, TEN_DAYS_OLD)
    lines = run_plan(repo, tmp_path, None)
    assert lines["mode"] == "full"
    assert lines["job_dev-image"] == "dev-image-check"
    assert "names no cron" in lines["reason"]
    assert "monthly" not in lines["reason"]


def test_a_scheduled_run_without_a_schedule_table_says_so(
    repo: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("GIT_COMMITTER_DATE", TEN_DAYS_OLD.isoformat())
    commit_file(repo, ".github/ci.toml", "Jobs only", TRUST_TEXT + JOBS_TEXT)
    lines = run_plan(repo, tmp_path, WEEKLY)
    assert lines["mode"] == "full"
    assert lines["job_images"] == "images-smoke"
    assert "no [schedule] table" in lines["reason"]
    assert "monthly" not in lines["reason"]


def test_decide_ignores_a_proof_on_a_scheduled_run() -> None:
    proof = Proof(TREE, tuple(dict.fromkeys(t for ts in STEPS.values() for t in ts)))
    for run in ("full", "moved"):
        decision = scope.decide(
            "schedule",
            cron(WEEKLY),
            [],
            SCOPES,
            steps=STEPS,
            proof=proof,
            scheduled=scope.Scheduled(run),
        )
        assert decision.mode == "full"
        assert decision.setup
        assert all(decision.targets.values())
        assert decision.agents == tuple(STEPS["agents"])


def test_a_weekly_run_after_a_recent_commit_runs_the_gate_ignoring_the_proof(
    repo: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    scheduled_checkout(repo, monkeypatch, TWO_DAYS_OLD)
    lines = run_plan(repo, tmp_path, WEEKLY)
    assert lines["mode"] == "full"
    assert lines["agents"] == "agents-check"
    assert lines["build"] == "build"
    assert lines["job_e2e"] == "test-e2e"
    assert lines["job_images"] == "images-smoke"
    assert lines["job_dev-image"] == ""
    assert "weekly" in lines["reason"]
    assert "main moved" in lines["reason"]


def test_a_quiet_weekly_run_checks_only_the_weekly_jobs(
    repo: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    scheduled_checkout(repo, monkeypatch, TEN_DAYS_OLD)
    lines = run_plan(repo, tmp_path, WEEKLY)
    assert lines["mode"] == "quiet"
    assert [lines[step] for step in scope.STEPS] == [""] * len(scope.STEPS)
    assert lines["agents"] == ""
    assert lines["setup"] == ""
    assert lines["job_images"] == "images-smoke"
    assert lines["job_e2e"] == ""
    assert lines["job_dev-image"] == ""
    assert "weekly" in lines["reason"]
    assert "has not moved in eight days" in lines["reason"]
    assert "gate did not run" in lines["reason"]


def test_a_weekly_run_without_now_fails_closed_to_a_full_run(
    repo: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    scheduled_checkout(repo, monkeypatch, TEN_DAYS_OLD)
    lines = run_plan(repo, tmp_path, WEEKLY, now=None)
    assert lines["mode"] == "full"
    assert lines["job_dev-image"] == "dev-image-check"
    assert "no --now" in lines["reason"]


def test_a_now_with_no_time_zone_is_an_error(
    repo: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    scheduled_checkout(repo, monkeypatch, TEN_DAYS_OLD)
    result = run_decide(
        repo,
        tmp_path,
        steps=STEPS_TEXT,
        event="schedule",
        payload=cron(WEEKLY),
        subcommand="plan",
        extra=("--now", "2026-11-08T03:17:00"),
    )
    assert result.returncode == 2
    assert "--now" in result.stderr
    assert "time zone" in result.stderr


def test_a_bad_commit_date_names_its_source() -> None:
    with pytest.raises(scope.ScopeError, match="committer date"):
        scope._parse_time("", "the committer date")


def _plan_outputs(tmp_path: Path, labels: Sequence[str], *extra: str) -> dict[str, str]:
    scopes = tmp_path / "scopes.toml"
    scopes.write_text('[always]\nlint = ["lint-shell"]\n', encoding="utf-8")
    settings = tmp_path / "ci.toml"
    settings.write_text(
        '[jobs.images]\npaths = ["containers/**"]\ntargets = ["images-smoke"]\n',
        encoding="utf-8",
    )
    event = tmp_path / "event.json"
    event.write_text(json.dumps(pull_request(*labels)), encoding="utf-8")
    changed = tmp_path / "changed.txt"
    changed.write_text("containers/app.Dockerfile\n", encoding="utf-8")
    result = subprocess.run(
        [
            sys.executable,
            "-m",
            "tools.ci.scope",
            "--scopes",
            str(scopes),
            "--settings",
            str(settings),
            "plan",
            "--event-name",
            "pull_request",
            "--event-path",
            str(event),
            "--changed-files",
            str(changed),
            "--now",
            "2026-01-01T00:00:00Z",
            *extra,
        ],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    return dict(
        line.split("=", 1) for line in result.stdout.splitlines() if "=" in line
    )


def test_ci_skip_is_ignored_without_the_steps(tmp_path: Path) -> None:
    """Without `--steps` there is no proof and no module that makes the label
    safe, so the plan runs as if it were absent, and says so."""
    ignored = _plan_outputs(tmp_path, ["ci:skip"])
    assert ignored["mode"] == "full"
    assert ignored["lint"] != ""
    assert ignored["job_images"] == "images-smoke"
    assert "ci:skip" in ignored["reason"]
    assert "ignored" in ignored["reason"]


def test_a_native_stack_merge_honors_the_top_layers_proof(
    repo: Path, tmp_path: Path
) -> None:
    # GitHub merges a native stack as one push of a merge commit per layer, so
    # HEAD^1 is the lower layer's merge, not main before the push.
    commit_file(repo, ".github/ci.toml", "Set it", TRUST_TEXT + JOBS_TEXT)
    before = git(repo, "rev-parse", "HEAD")
    git(repo, "checkout", "-q", "-b", "l1")
    commit_file(repo, "docs/one.md", "Layer one")
    git(repo, "checkout", "-q", "-b", "l2")
    proven = commit_file(
        repo, "apps/web/src/main.ts", "Layer two\n\nCI-Verified: {tree} lint-py"
    )
    git(repo, "checkout", "-q", "main")
    git(repo, "merge", "-q", "--no-ff", "-m", "Merge layer one", "l1")
    git(repo, "merge", "-q", "--no-ff", "-m", "Merge layer two", "l2")
    assert git(repo, "rev-parse", "HEAD^1") != before
    assert scope.tree_under_test(repo) == proven
    assert scope.push_base(repo, before) == (before, "")
    assert scope.settings_before_merge(repo, before=before).main == "trust"
    assert scope.changed_files("push", {"before": before}, repo) == [
        "apps/web/src/main.ts",
        "docs/one.md",
    ]
    lines = outputs(
        run_decide(repo, tmp_path, steps=STEPS_TEXT, payload={"before": before})
    )
    assert lines["lint"] == "lint-web"
    assert proven in lines["reason"]
