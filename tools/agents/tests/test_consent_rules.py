"""The consent check: AGENTS.md states the commit, push and pull-request rules
once, no other instruction file copies them, and the files that act on them
link to the section, each held only where its module is selected."""

from __future__ import annotations

import re
import tomllib
from pathlib import Path

import pytest

from tools.agents import consent_rules
from tools.ci import targets

REPO = Path(__file__).resolve().parents[3]

LINK = "[the rules](AGENTS.md#commits-pushes-and-pull-requests)"

# One id per rule the section states, with the module whose block carries it.
# Rewording AGENTS.md may change a statement's phrases; it never changes this
# list, and a rule is never dropped from it to fit a rewording.
FIXED_IDS = {
    "local-same-turn": ("core",),
    "local-means": ("core",),
    "local-own-request": ("core",),
    "local-not-a-request": ("core",),
    "local-change-files-and-stop": ("core",),
    "local-rhythm-not-consent": ("core",),
    "pr-merge-own-request": ("core",),
    "ci-run-own-request": ("core",),
    "online-default": ("core",),
    "online-switch-off": ("core",),
    "online-one-branch": ("core",),
    "online-lapses": ("core",),
    "online-unsure-is-local": ("core",),
    "online-push-at-boundary": ("core",),
    "exceptions-exactly-what-they-name": ("openspec",),
    "stack-submit": ("openspec", "advanced-runs"),
    "stack-update": ("openspec", "advanced-runs"),
    "stack-merge-own-request": ("openspec", "advanced-runs"),
    "loop-commits-each-scope": ("openspec",),
    "loop-start-is-consent": ("openspec",),
    "loop-never-main": ("openspec",),
    "loop-wave": ("openspec", "advanced-runs"),
    "loop-local-limits": ("openspec", "advanced-runs"),
    "loop-local-limits-serial": ("openspec", "!advanced-runs"),
    "loop-online-push": ("openspec",),
    "standing-commit-answer": ("openspec",),
    "standing-dont-commit": ("openspec",),
    "standing-without-answer": ("openspec",),
    "fu-start-is-request": ("openspec", "advanced-runs"),
    "fu-start-is-request-no-stack": ("openspec", "!advanced-runs"),
    "fu-adds-outside-loop": ("openspec",),
    "fu-never-main": ("openspec",),
    "fu-lapse": ("openspec",),
}


def _statements(module: str | None = None) -> list[consent_rules.Statement]:
    return [
        s for s in consent_rules.STATEMENTS if module is None or module in s.modules
    ]


def _section(statements: list[consent_rules.Statement]) -> str:
    body = "\n\n".join(" ".join(s.phrases) for s in statements)
    return f"## Commits, pushes and pull requests\n\n{body}\n"


def _tree(
    tmp_path: Path,
    *,
    modules: list[str] | None = None,
    statements: list[consent_rules.Statement] | None = None,
) -> Path:
    """A compliant tree: AGENTS.md's section states every statement given
    (all of them by default), and every link file links to it. With
    `modules`, an answers file selects them and only their link files are
    written."""
    chosen = _statements() if statements is None else statements
    agents = f"# Guide\n\n## Working rules\n\n- Inspect first.\n\n{_section(chosen)}"
    agents += "\n## Validation\n\nRun the checks.\n"
    (tmp_path / "AGENTS.md").write_text(agents, encoding="utf-8")
    for path, module in consent_rules.LINK_FILES:
        if modules is not None and module not in {"core", *modules}:
            continue
        target = tmp_path / path
        target.parent.mkdir(parents=True, exist_ok=True)
        depth = path.count("/")
        relative = "../" * depth + "AGENTS.md"
        link = LINK.replace("AGENTS.md", relative)
        target.write_text(f"# {path}\n\nWhat is covered: {link}.\n", encoding="utf-8")
    if modules is not None:
        answers = tmp_path / ".agents/selection.toml"
        answers.parent.mkdir(parents=True, exist_ok=True)
        listed = ", ".join(f'"{m}"' for m in modules)
        answers.write_text(f"modules = [{listed}]\n", encoding="utf-8")
    return tmp_path


def _messages(root: Path) -> list[str]:
    return [str(finding) for finding in consent_rules.check(root)]


def test_statement_ids_are_the_fixed_set() -> None:
    found = {s.id: s.modules for s in consent_rules.STATEMENTS}
    assert len(found) == len(consent_rules.STATEMENTS), "a statement id repeats"
    assert found == FIXED_IDS
    for statement in consent_rules.STATEMENTS:
        assert statement.phrases, f"{statement.id} has no phrase"


def test_compliant_tree_passes(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    root = _tree(tmp_path)
    assert _messages(root) == []
    assert consent_rules.main(["--root", str(root)]) == 0
    assert capsys.readouterr().err == ""


def test_missing_statement_is_reported(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    dropped = next(s for s in consent_rules.STATEMENTS if s.id == "online-one-branch")
    root = _tree(tmp_path, statements=[s for s in _statements() if s is not dropped])
    messages = _messages(root)
    assert len(messages) == 1
    assert messages[0].startswith("AGENTS.md: ")
    assert "online-one-branch" in messages[0]
    assert consent_rules.main(["--root", str(root)]) == 1
    printed = capsys.readouterr().err.splitlines()
    assert printed == messages


def test_missing_section_reports_every_statement(tmp_path: Path) -> None:
    root = _tree(tmp_path)
    agents = root / "AGENTS.md"
    agents.write_text(
        agents.read_text(encoding="utf-8").replace(
            "## Commits, pushes and pull requests", "## Something else"
        ),
        encoding="utf-8",
    )
    messages = _messages(root)
    assert any("has no '## Commits, pushes and pull requests'" in m for m in messages)
    for statement in consent_rules.STATEMENTS:
        assert any(f"'{statement.id}'" in m for m in messages), statement.id


def test_copied_statement_is_reported(tmp_path: Path) -> None:
    root = _tree(tmp_path)
    copied = next(s for s in consent_rules.STATEMENTS if s.id == "loop-wave")
    skill = root / ".agents/skills/some-skill/SKILL.md"
    skill.parent.mkdir(parents=True)
    # Wrapped over lines and in a blockquote, as a copy usually is.
    quoted = "\n> ".join(" ".join(copied.phrases).split(" "))
    skill.write_text(f"# Some skill\n\n> {quoted}\n", encoding="utf-8")
    claude = root / "CLAUDE.md"
    claude.write_text(
        claude.read_text(encoding="utf-8")
        + "\n"
        + " ".join(_statements("core")[0].phrases)
        + "\n",
        encoding="utf-8",
    )
    messages = _messages(root)
    assert len(messages) == 2
    assert any(
        m.startswith(".agents/skills/some-skill/SKILL.md: ") and "'loop-wave'" in m
        for m in messages
    )
    assert any(
        m.startswith("CLAUDE.md: ") and "'local-same-turn'" in m for m in messages
    )


def test_statement_outside_the_section_is_reported(tmp_path: Path) -> None:
    root = _tree(tmp_path)
    agents = root / "AGENTS.md"
    again = " ".join(_statements("core")[0].phrases)
    agents.write_text(
        agents.read_text(encoding="utf-8") + f"\n{again}\n", encoding="utf-8"
    )
    messages = _messages(root)
    assert len(messages) == 1
    assert messages[0].startswith("AGENTS.md: ")
    assert "'local-same-turn'" in messages[0]


def test_one_phrase_alone_is_not_a_copy(tmp_path: Path) -> None:
    # Short fragments a procedure names -- a wave's branch pattern, its merge
    # command, the loop's commit scope -- are not a copy without the rest of
    # their statement, as references/task-loop.md names them.
    root = _tree(tmp_path)
    skill = root / ".agents/skills/some-skill/SKILL.md"
    skill.parent.mkdir(parents=True)
    skill.write_text(
        "# Some skill\n\nMerge `wave/<change>/WP-NNN` with `git merge --no-ff`, "
        "and commit each review scope.\n",
        encoding="utf-8",
    )
    assert _messages(root) == []


def test_one_distinctive_phrase_is_a_copy(tmp_path: Path) -> None:
    root = _tree(tmp_path)
    statement = next(
        s for s in consent_rules.STATEMENTS if s.id == "fu-start-is-request"
    )
    skill = root / ".agents/skills/some-skill/SKILL.md"
    skill.parent.mkdir(parents=True)
    # The full sentence alone, without the statement's shorter phrase.
    skill.write_text(f"# Some skill\n\n{statement.phrases[0]}\n", encoding="utf-8")
    messages = _messages(root)
    assert len(messages) == 1
    assert messages[0].startswith(".agents/skills/some-skill/SKILL.md: ")
    assert "'fu-start-is-request'" in messages[0]


def test_missing_link_is_reported(tmp_path: Path) -> None:
    root = _tree(tmp_path)
    for path in ("CLAUDE.md", ".agents/skills/openspec-ship/SKILL.md"):
        (root / path).write_text("# No link here\n\nSee AGENTS.md.\n", encoding="utf-8")
    (root / ".agents/skills/openspec-walkthrough/SKILL.md").unlink()
    messages = _messages(root)
    assert sorted(m.split(":")[0] for m in messages) == [
        ".agents/skills/openspec-ship/SKILL.md",
        ".agents/skills/openspec-walkthrough/SKILL.md",
        "CLAUDE.md",
    ]
    assert all("AGENTS.md#commits-pushes-and-pull-requests" in m for m in messages)


@pytest.mark.parametrize(
    "target",
    [
        "AGENTS.md#commits-pushes-and-pull-requests",
        "../../AGENTS.md#commits-pushes-and-pull-requests",
        "../../../AGENTS.md",
        "../../../AGENTS.md#validation",
        "../../../CLAUDE.md#commits-pushes-and-pull-requests",
    ],
)
def test_link_that_does_not_resolve_to_the_section_is_reported(
    tmp_path: Path, target: str
) -> None:
    root = _tree(tmp_path)
    path = ".agents/skills/openspec-ship/SKILL.md"
    (root / path).write_text(
        f"# Ship\n\nSee [the rules]({target}).\n", encoding="utf-8"
    )
    messages = _messages(root)
    assert len(messages) == 1
    assert messages[0].startswith(f"{path}: does not link")


@pytest.mark.parametrize(
    "path",
    [
        ".agents/skills/change-workflow/SKILL.md",
        ".agents/skills/change-workflow/references/full-unattended.md",
        ".agents/skills/change-workflow/references/standing-answers.md",
    ],
)
def test_backticked_path_is_a_reference(tmp_path: Path, path: str) -> None:
    # Where the skills contract keeps a file from linking outside the skills
    # root -- a SKILL.md beside reference files, and a reference file -- it
    # names the section by its backticked path instead.
    root = _tree(tmp_path)
    (root / path).write_text(
        "# Skill\n\nWhat is covered: `AGENTS.md#commits-pushes-and-pull-requests`.\n",
        encoding="utf-8",
    )
    assert _messages(root) == []


@pytest.mark.parametrize("path", ["CLAUDE.md", ".agents/skills/openspec-ship/SKILL.md"])
def test_backticked_path_is_not_enough_where_a_link_is_allowed(
    tmp_path: Path, path: str
) -> None:
    # CLAUDE.md and a skill whose SKILL.md is its only file may link out, so
    # they link.
    root = _tree(tmp_path)
    (root / path).write_text(
        "# Skill\n\nWhat is covered: `AGENTS.md#commits-pushes-and-pull-requests`.\n",
        encoding="utf-8",
    )
    messages = _messages(root)
    assert len(messages) == 1
    assert messages[0].startswith(f"{path}: does not link")


def test_change_workflow_names_the_section_without_openspec(tmp_path: Path) -> None:
    # A repository rendered without the openspec module drops change-workflow's
    # references, leaving its SKILL.md a single file. Its text is the
    # template's, where the skill has references and may not link out, so its
    # backticked path still refers to the section.
    root = _tree(tmp_path, modules=[])
    path = ".agents/skills/change-workflow/SKILL.md"
    (root / path).write_text(
        "# Skill\n\nWhat is covered: `AGENTS.md#commits-pushes-and-pull-requests`.\n",
        encoding="utf-8",
    )
    skill = (root / path).parent
    assert [p for p in skill.rglob("*") if p.is_file()] == [root / path]
    assert _messages(root) == []


@pytest.mark.parametrize(
    "named",
    [
        "AGENTS.md#commits-pushes-and-pull-requests",
        "`AGENTS.md`",
        "`AGENTS.md#validation`",
        "`CLAUDE.md#commits-pushes-and-pull-requests`",
    ],
)
def test_other_names_are_not_a_reference(tmp_path: Path, named: str) -> None:
    root = _tree(tmp_path)
    path = ".agents/skills/change-workflow/references/full-unattended.md"
    (root / path).write_text(f"# Skill\n\nSee {named}.\n", encoding="utf-8")
    messages = _messages(root)
    assert len(messages) == 1
    assert messages[0].startswith(f"{path}: does not link")


def test_link_in_angle_brackets_resolves(tmp_path: Path) -> None:
    root = _tree(tmp_path)
    path = ".agents/skills/openspec-ship/SKILL.md"
    target = "<./../../../AGENTS.md#commits-pushes-and-pull-requests>"
    (root / path).write_text(
        f"# Ship\n\nSee [the rules]({target}).\n", encoding="utf-8"
    )
    assert _messages(root) == []


def _marked_section(root: Path, outside: list[consent_rules.Statement]) -> None:
    """AGENTS.md's section with the openspec statements inside an `openspec`
    block, but for `outside`, which follow it."""
    inside = [s for s in _statements("openspec") if s not in outside]
    body = "\n\n".join(
        [
            *(" ".join(s.phrases) for s in _statements("core")),
            "<!-- module:begin openspec -->",
            *(" ".join(s.phrases) for s in inside),
            "<!-- module:end openspec -->",
            *(" ".join(s.phrases) for s in outside),
        ]
    )
    text = f"# Guide\n\n## Commits, pushes and pull requests\n\n{body}\n"
    (root / "AGENTS.md").write_text(text, encoding="utf-8")


def test_openspec_statement_outside_its_block_is_reported(tmp_path: Path) -> None:
    root = _tree(tmp_path)
    moved = next(
        s for s in consent_rules.STATEMENTS if s.id == "standing-commit-answer"
    )
    _marked_section(root, [moved])
    messages = _messages(root)
    assert len(messages) == 1
    assert messages[0].startswith("AGENTS.md: ")
    assert "'standing-commit-answer'" in messages[0]
    assert "openspec" in messages[0]


def test_openspec_statements_inside_their_block_pass(tmp_path: Path) -> None:
    root = _tree(tmp_path)
    _marked_section(root, [])
    assert _messages(root) == []


def test_openspec_statements_skipped_without_the_module(tmp_path: Path) -> None:
    root = _tree(
        tmp_path, modules=["core", "agents", "python"], statements=_statements("core")
    )
    assert _messages(root) == []
    # The same section in a repository with OpenSpec and advanced-runs misses
    # every one of its statements but the variant that holds only without the
    # module.
    (root / ".agents/selection.toml").write_text(
        'modules = ["core", "agents", "openspec", "advanced-runs"]\n',
        encoding="utf-8",
    )
    missing = {s.id for s in _statements("openspec")} - {
        "loop-local-limits-serial",
        "fu-start-is-request-no-stack",
    }
    messages = _messages(root)
    for statement_id in missing:
        assert any(f"'{statement_id}'" in m for m in messages), statement_id


def test_a_statement_of_two_modules_needs_both(tmp_path: Path) -> None:
    """The wave statement belongs to openspec and advanced-runs: a selection
    with openspec and without the module states no wave, so its section needs
    neither the wave statement nor the local limits that go with a sub-branch.
    The variant of the local limits that holds only without the module is
    required in exactly the opposite case: without the module its text must be
    there, and with it the variant is not held."""

    def sub(name: str) -> Path:
        folder = tmp_path / name
        folder.mkdir()
        return folder

    without = ["core", "agents", "openspec"]
    with_module = [*without, "advanced-runs"]
    wave_and_limits = {"loop-wave", "loop-local-limits"}
    variant = "loop-local-limits-serial"

    # Without the module: no wave text is required, the variant's is.
    chosen = [s for s in _statements() if s.id not in wave_and_limits]
    root = _tree(sub("without"), modules=without, statements=chosen)
    assert _messages(root) == []
    missing = [s for s in chosen if s.id != variant]
    root = _tree(sub("missing"), modules=without, statements=missing)
    messages = _messages(root)
    assert any(f"'{variant}'" in m for m in messages), messages
    assert not any(f"'{s}'" in m for m in messages for s in wave_and_limits)

    # With the module: the wave and its limits are required, the variant is not.
    held = [s for s in _statements() if s.id != variant]
    root = _tree(sub("with"), modules=with_module, statements=held)
    assert _messages(root) == []
    bare = [s for s in held if s.id not in wave_and_limits]
    root = _tree(sub("bare"), modules=with_module, statements=bare)
    messages = _messages(root)
    for statement_id in wave_and_limits:
        assert any(f"'{statement_id}'" in m for m in messages), statement_id
    assert not any(f"'{variant}'" in m for m in messages)


def test_a_selection_without_advanced_runs_needs_no_stack_statement(
    tmp_path: Path,
) -> None:
    """Stacks belong to the advanced-runs module: a selection with openspec and
    without it requires none of the stack statements nor the full-unattended
    statement that names a stack, and requires the variant that names none.
    With the module the variant is not held."""

    def sub(name: str) -> Path:
        folder = tmp_path / name
        folder.mkdir()
        return folder

    stack = {
        "stack-submit",
        "stack-update",
        "stack-merge-own-request",
        "fu-start-is-request",
    }
    variant = "fu-start-is-request-no-stack"
    without = ["core", "agents", "openspec"]
    with_module = [*without, "advanced-runs"]

    # Without the module: no stack text is required, the variant's is.
    chosen = [s for s in _statements() if s.id not in stack]
    root = _tree(sub("without"), modules=without, statements=chosen)
    assert _messages(root) == []
    missing = [s for s in chosen if s.id != variant]
    root = _tree(sub("missing"), modules=without, statements=missing)
    messages = _messages(root)
    assert any(f"'{variant}'" in m for m in messages), messages
    assert not any(f"'{s}'" in m for m in messages for s in stack)

    # With the module: the stack statements are required, the variant is not.
    held = [s for s in _statements() if s.id != variant]
    root = _tree(sub("with"), modules=with_module, statements=held)
    assert _messages(root) == []
    bare = [s for s in held if s.id not in stack]
    root = _tree(sub("bare"), modules=with_module, statements=bare)
    messages = _messages(root)
    for statement_id in stack:
        assert any(f"'{statement_id}'" in m for m in messages), statement_id
    assert not any(f"'{variant}'" in m for m in messages)


def test_a_module_named_with_a_bang_holds_where_it_is_left_out() -> None:
    """A `!` name holds where its module is left out: a selection that names
    the module, or the template's no-selection case, does not hold it."""
    assert consent_rules.is_selected("!advanced-runs", ["core", "openspec"])
    assert not consent_rules.is_selected(
        "!advanced-runs", ["core", "openspec", "advanced-runs"]
    )
    assert consent_rules.is_selected("!advanced-runs", None)
    assert consent_rules.is_selected("advanced-runs", ["core", "advanced-runs"])
    assert not consent_rules.is_selected("advanced-runs", ["core", "openspec"])


def test_link_files_of_an_unselected_module_are_skipped(tmp_path: Path) -> None:
    root = _tree(tmp_path, modules=["core", "agents"], statements=_statements("core"))
    # Link files of the unselected module, present and without a link, and
    # copying an openspec statement: none of it is held.
    copied = " ".join(_statements("openspec")[0].phrases)
    for path, module in consent_rules.LINK_FILES:
        if module == "openspec":
            target = root / path
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(f"# No link\n\n{copied}\n", encoding="utf-8")
    assert _messages(root) == []
    (root / ".agents/selection.toml").write_text(
        'modules = ["core", "agents", "openspec"]\n', encoding="utf-8"
    )
    unlinked = {m.split(":")[0] for m in _messages(root) if "does not link" in m}
    assert unlinked == {
        p for p, module in consent_rules.LINK_FILES if module == "openspec"
    }


def test_invalid_answers_file_is_reported(tmp_path: Path) -> None:
    root = _tree(tmp_path, modules=["core"])
    (root / ".agents/selection.toml").write_text("modules = [\n", encoding="utf-8")
    messages = _messages(root)
    assert len(messages) == 1
    assert messages[0].startswith(".agents/selection.toml: ")


def _repo_statements() -> list[consent_rules.Statement]:
    modules = consent_rules.read_selection(REPO)
    return [s for s in consent_rules.STATEMENTS if consent_rules.applies(s, modules)]


def test_template_agents_md_makes_every_statement() -> None:
    text = (REPO / "AGENTS.md").read_text(encoding="utf-8")
    findings = consent_rules.check_agents_md(text, _repo_statements())
    assert [str(f) for f in findings] == []


def _repo_findings(relative: str) -> list[str]:
    """The consent check's findings on the real tree for one file."""
    return [str(f) for f in consent_rules.check(REPO) if f.path == relative]


def test_template_claude_md_links_and_does_not_copy() -> None:
    path = REPO / consent_rules.CLAUDE
    assert consent_rules.links_to_section(
        path.read_text(encoding="utf-8"), path, REPO
    ), "CLAUDE.md does not link to AGENTS.md#commits-pushes-and-pull-requests"
    assert _repo_findings(consent_rules.CLAUDE) == []


@pytest.mark.parametrize(
    "relative",
    [path for path, _ in consent_rules.LINK_FILES if path != consent_rules.CLAUDE],
)
def test_template_skills_link_and_do_not_copy(relative: str) -> None:
    module = dict(consent_rules.LINK_FILES)[relative]
    if not consent_rules.is_selected(module, consent_rules.read_selection(REPO)):
        pytest.skip(f"the {module} module is not selected")
    path = REPO / relative
    assert consent_rules.links_to_section(
        path.read_text(encoding="utf-8"), path, REPO
    ), f"{relative} does not refer to AGENTS.md#commits-pushes-and-pull-requests"
    assert _repo_findings(relative) == []


def test_every_listed_file_exists_and_none_is_retired() -> None:
    selection = consent_rules.read_selection(REPO)
    for relative, module in consent_rules.LINK_FILES:
        assert "openspec-autopilot" not in relative, (
            f"{relative} is the retired autopilot skill; autopilot is a flag of openspec-ship"
        )
        if consent_rules.is_selected(module, selection):
            assert (REPO / relative).is_file(), (
                f"{relative} is listed but does not exist"
            )


def _step(root: Path, step: str) -> set[str]:
    """The targets the gate's `step` runs, from .github/ci.toml."""
    for line in targets.steps_text(root).splitlines():
        name, *names = line.split()
        if name == step:
            return set(names)
    return set()


def test_make_test_runs_the_consent_check() -> None:
    # This repository keeps no Makefile: the gate's test step lists its
    # targets in .github/ci.toml, and .agents/project.toml maps each one.
    assert "consent-check" in _step(REPO, "test")
    assert targets.describe(REPO, "consent-check") == (
        "uv run python -m tools.agents.consent_rules"
    ), "the consent-check target does not run tools.agents.consent_rules"
    # A pull request narrowed by an area label still runs it.
    scopes_file = REPO / ".github" / "ci-scopes.toml"
    if not scopes_file.is_file():  # the ci-scopes module is switched off
        return
    scopes = tomllib.loads(scopes_file.read_text(encoding="utf-8"))
    assert "consent-check" in scopes["always"]["test"]


def _agents_section(heading: str) -> str:
    """One second-level section of the repository's AGENTS.md, flattened."""
    text = (REPO / "AGENTS.md").read_text(encoding="utf-8")
    match = re.search(rf"^## {re.escape(heading)}\n(.*?)(?=^## |\Z)", text, re.M | re.S)
    assert match, f"AGENTS.md has no '## {heading}' section"
    return consent_rules.flatten(match.group(1))


def test_proof_paragraph_asks_for_the_commit_only_locally() -> None:
    # Online the session default covers the commit that carries the proof, so
    # only a local session asks for it.
    validation = _agents_section("Validation")
    if not consent_rules.is_selected("ci-proof", consent_rules.read_selection(REPO)):
        pytest.skip("the ci-proof module is not selected")
    clause = "when the commit that carries the proof was not requested, ask for it"
    assert clause in validation
    assert re.search(rf"\b[Ll]ocally, {re.escape(clause)}", validation), (
        "AGENTS.md's proof paragraph asks for the proof's commit without "
        "saying it is the local case"
    )
