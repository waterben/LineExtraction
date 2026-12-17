"""The project overlay: its check, its matcher and the committed file.

The check's cases are TOML text parsed the way the tool parses the file, so
a finding names the key as a reader of the file sees it.
"""

from __future__ import annotations

import re
import tomllib
from pathlib import Path

import pytest

from tools.agents import project_overlay
from tools.ci import targets
from tools.ci.proof import parse_steps

ROOT = Path(__file__).resolve().parents[3]
OVERLAY = ROOT / ".agents" / "project.toml"

# Each broken overlay and a fragment of the finding it must produce.
FAULTS: tuple[tuple[str, str], ...] = (
    ('[hard_stops]\nid = "x"\n', "unknown key 'hard_stops'"),
    ('stops = "x"\n', "stops must be an array of [[stops]] tables"),
    ('[[stops]]\nwhy = "y"\n', "stops[0]: missing id"),
    ('[[stops]]\nid = "x"\n', "stops[0] 'x': missing why"),
    ('[[stops]]\nid = "x"\nwhy = "y"\nowner = "z"\n', "unknown key 'owner'"),
    ('[[stops]]\nid = "toolchain"\nwhy = "y"\n', "id names a grant class"),
    ('[[stops]]\nid = "credential"\nwhy = "y"\n', "id names a grant class"),
    (
        '[[stops]]\nid = "x"\nwhy = "y"\ngrant = "credential"\n',
        "grant 'credential' is not one of toolchain, recorded-contract",
    ),
    (
        '[[stops]]\nid = "x"\nwhy = "y"\ngrant = 3\n',
        "grant 3 is not one of toolchain",
    ),
    (
        '[[stops]]\nid = "x"\nwhy = "y"\n[[stops]]\nid = "x"\nwhy = "z"\n',
        "id 'x' is already the id of stops[0]",
    ),
    (
        '[[stops]]\nid = "x"\nwhy = "y"\npaths = ["/etc/passwd"]\n',
        "glob '/etc/passwd' is absolute",
    ),
    ('[[stops]]\nid = "x"\nwhy = "y"\npaths = ["!a/**"]\n', "glob '!a/**' is negated"),
    ('[[stops]]\nid = "x"\nwhy = "y"\npaths = ["../a"]\n', "glob '../a' climbs out"),
    ('[[stops]]\nid = "x"\nwhy = "y"\npaths = [" "]\n', "glob ' ' is empty"),
    (
        '[[stops]]\nid = "x"\nwhy = "y"\npaths = "a/**"\n',
        "paths must be a list of strings",
    ),
    ("[paths]\nstricts = []\n", "unknown key 'stricts'"),
    ('commands = "make"\n', "commands must be a table"),
    ("[commands]\nrun = 1\n", "unknown key 'run'"),
    ('[commands]\nmodule = "python3 x.py"\n', "module must name {module} or {path}"),
    ('[commands]\nmodule = "python3 {path} {file}"\n', "only the {module} and {path}"),
    ('[commands]\nmodule = " "\n', "module must be a non-empty string"),
    ('[commands]\nmake = "x"\n', "make must be a table of target = command"),
    ('[commands.make]\nTest_Py = "x"\n', "target 'Test_Py' is not lowercase"),
    ('[commands.make]\ncheck = ""\n', "check must be a non-empty command"),
    ('[commands.make]\ncheck = "x {doc}"\n', "brace that is not a {NAME}"),
    (
        '[[stops]]\nid = "x"\nwhy = "y"\npaths = ["./samples/**"]\n',
        "glob './samples/**' is written 'samples/**' in normal form",
    ),
    (
        '[[stops]]\nid = "x"\nwhy = "y"\npaths = ["samples/"]\n',
        "glob 'samples/' is written 'samples' in normal form",
    ),
    (
        '[paths]\nrecorded = ["samples//x/**"]\n',
        "glob 'samples//x/**' is written 'samples/x/**' in normal form",
    ),
    (
        '[[stops]]\nid = "x"\nwhy = "y"\npaths = []\n',
        "stops[0] 'x': paths must not be empty",
    ),
    (
        '[[surfaces]]\nname = "api"\nwhy = "y"\npaths = []\n',
        "surfaces[0] 'api': paths must not be empty",
    ),
    ('[paths]\nrecorded = ["../x"]\n', "glob '../x' climbs out"),
    ('paths = "a"\n', "paths must be a table"),
    ('[[checks]]\npaths = ["a/**"]\nwhy = "y"\n', "checks[0]: missing run"),
    (
        '[[checks]]\npaths = ["a/**"]\nwhy = "y"\nrun = []\n',
        "checks[0]: run must not be empty",
    ),
    ('[[checks]]\npaths = ["a/**"]\nwhy = "y"\nrun = [""]\n', "run has an empty entry"),
    ('[[checks]]\nwhy = "y"\nrun = ["make x"]\n', "checks[0]: missing paths"),
    (
        '[[checks]]\npaths = ["a/**"]\nwhy = "y"\nrun = ["make x"]\nci = "yes"\n',
        "ci must be true or false",
    ),
    ('[review]\npriority = ["x"]\n', "unknown key 'priority'"),
    ("[review]\npriorities = [1]\n", "priorities must be a list of strings"),
    ('[[surfaces]]\nwhy = "y"\n', "surfaces[0]: missing name"),
    (
        '[[surfaces]]\nname = "api"\nwhy = "y"\npaths = ["../api"]\n',
        "glob '../api' climbs out",
    ),
)


def _findings(text: str) -> list[str]:
    return project_overlay.check(tomllib.loads(text))


def test_check_reports_each_fault() -> None:
    for text, expected in FAULTS:
        findings = _findings(text)
        assert any(expected in finding for finding in findings), (text, findings)


def test_check_accepts_a_complete_overlay() -> None:
    text = """
[[stops]]
id = "no-new-fixtures"
why = "the sample runs are byte-compared"
paths = ["samples/**"]

[[stops]]
id = "vendor-engine"
why = "the engine's licence forbids vendoring"
paths = ["third_party/**"]
grant = "toolchain"

[paths]
strict = ["deploy/**"]
recorded = ["samples/**"]
generated = ["api/schema.json"]

[[checks]]
paths = ["deploy/**"]
run = ["make smoke"]
why = "the deployment files need the smoke test"
ci = false

[review]
priorities = ["a sample run changed without a stop"]

[[surfaces]]
name = "ingest"
why = "the first place an attacker writes"
paths = ["src/ingest/**"]
"""
    assert _findings(text) == []


def test_missing_file_is_empty(tmp_path: Path) -> None:
    overlay = project_overlay.load(tmp_path / "absent.toml")
    assert overlay == {}
    assert project_overlay.check(overlay) == []


def test_grant_classes_match_the_planning_module() -> None:
    change_settings = pytest.importorskip("tools.planning.change_settings")
    # tools/planning is the optional openspec module's; this copy is core,
    # so the two are compared only where that module is present.
    assert project_overlay.GRANTS == change_settings.GRANTS
    assert project_overlay.NEVER_GRANTED == change_settings.NEVER_GRANTED


MATCH_OVERLAY = """
[[stops]]
id = "never-edit-samples"
why = "the sample runs are byte-compared"
paths = ["sequences/**"]

[[stops]]
id = "judged-rule"
why = "a rule no path can be matched against"

[paths]
strict = ["deploy/**"]
recorded = ["sequences/**", "golden/**"]
generated = ["api/schema.json"]

[[checks]]
paths = ["deploy/**"]
run = ["make smoke", "echo a, b"]
why = "the deployment files need the smoke test"

[[surfaces]]
name = "ingest"
why = "the first place an attacker writes"
paths = ["src/ingest/**"]
"""


def test_match_names_the_entries(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    overlay = tomllib.loads(MATCH_OVERLAY)
    lines = project_overlay.match(
        overlay,
        [
            "sequences/a/run.csv",
            "deploy/compose.yaml",
            "api/schema.json",
            "src/ingest/parse.py",
        ],
    )
    assert "recorded\tsequences/**\tsequences/a/run.csv" in lines
    assert "strict\tdeploy/**\tdeploy/compose.yaml" in lines
    assert "generated\tapi/schema.json\tapi/schema.json" in lines
    # Each run command is its own trailing column, so a comma inside one survives.
    assert "check\tdeploy/**\tdeploy/compose.yaml\tmake smoke\techo a, b" in lines
    assert "stop\tnever-edit-samples\tsequences/a/run.csv" in lines
    assert "surface\tingest\tsrc/ingest/parse.py" in lines
    # A stop without paths is printed for every invocation, as judged.
    assert "stop\tjudged-rule\tjudged" in lines
    # No glob matches golden/**, so no line names it.
    assert not any("golden/**" in line for line in lines)

    # Nothing matches: only the judged stop remains, and the command exits 0.
    assert project_overlay.match(overlay, ["README.md"]) == [
        "stop\tjudged-rule\tjudged"
    ]
    overlay_file = tmp_path / "project.toml"
    overlay_file.write_text(MATCH_OVERLAY, encoding="utf-8")
    assert (
        project_overlay.main(["--overlay", str(overlay_file), "match", "README.md"])
        == 0
    )
    assert capsys.readouterr().out == "stop\tjudged-rule\tjudged\n"


CLEAN = """
[[stops]]
id = "sample-runs"
why = "byte-compared"
paths = ["samples/**"]

[paths]
recorded = ["samples/**"]

[[checks]]
paths = ["deploy/**"]
run = ["make smoke"]
why = "deploy"
"""


def _run(tmp_path: Path, text: str, *args: str) -> int:
    overlay_file = tmp_path / "project.toml"
    overlay_file.write_text(text, encoding="utf-8")
    return project_overlay.main(["--overlay", str(overlay_file), *args])


def test_check_command_exits_0_on_a_clean_overlay(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    assert _run(tmp_path, CLEAN, "check") == 0
    assert capsys.readouterr().out == "Project overlay check passed.\n"


@pytest.mark.parametrize(
    ("text", "finding"),
    [
        (
            '[[stops]]\nid = "x"\nwhy = "y"\ngrant = "credential"\n',
            "grant 'credential' is not one of toolchain, recorded-contract",
        ),
        (
            '[[stops]]\nid = "x"\nwhy = "y"\n[[stops]]\nid = "x"\nwhy = "z"\n',
            "id 'x' is already the id of stops[0]",
        ),
        ('[hard_stops]\nid = "x"\n', "unknown key 'hard_stops'"),
    ],
)
def test_check_command_exits_1_and_prints_each_finding(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    text: str,
    finding: str,
) -> None:
    assert _run(tmp_path, text, "check") == 1
    assert finding in capsys.readouterr().out


def test_check_command_exits_2_on_unreadable_toml(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    assert _run(tmp_path, "[[stops\nid = ", "check") == 2
    assert "project.toml" in capsys.readouterr().err


def test_match_command_refuses_a_malformed_overlay(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    bad = '[[stops]]\nid = "x"\nwhy = "y"\npaths = ["/etc/passwd"]\n'
    assert _run(tmp_path, bad, "match", "samples/a.csv") == 1
    captured = capsys.readouterr()
    assert "glob '/etc/passwd' is absolute" in captured.err
    assert captured.out == ""


ANSWERS = ROOT / ".agents/selection.toml"
AGENTS_MODULE = ROOT / "tools" / "scaffold" / "modules" / "agents.toml"


def _assert_committed_overlay(text: str, answers: Path) -> None:
    overlay = tomllib.loads(text)
    # Every repository's file passes the check.
    assert project_overlay.check(overlay) == []

    # A generated repository fills the file in and may delete the examples, so
    # only the template, which has no answers file, is held to its examples
    # and to emptiness.
    if not answers.exists():
        for example in ("# [[stops]]", "# [[checks]]", "# [[surfaces]]"):
            assert example in text, example
        assert overlay.get("stops", []) == []
        assert overlay.get("checks", []) == []
        assert overlay.get("surfaces", []) == []
        assert overlay.get("review", {}).get("priorities", []) == []
        assert overlay.get("commands", {}) == {}
        assert "# [commands]" in text
        assert overlay.get("paths", {}) == {
            "strict": [],
            "recorded": [],
            "generated": [],
        }


def test_committed_overlay_is_empty() -> None:
    _assert_committed_overlay(OVERLAY.read_text(encoding="utf-8"), ANSWERS)

    # A file no module owns stays in every selection; a repository without
    # the scaffold carries no manifests to ask.
    if AGENTS_MODULE.is_file():
        modules = tomllib.loads(AGENTS_MODULE.read_text(encoding="utf-8"))
        assert ".agents/project.toml" in modules["owns"]


FILLED_OVERLAY = """\
[paths]
strict = []
recorded = []
generated = []

[review]
priorities = []

[[stops]]
id = "sample-runs"
why = "the sample runs are byte-compared against recorded output"
paths = ["samples/**"]
grant = "recorded-contract"
"""


def test_a_generated_overlay_needs_no_commented_examples(tmp_path: Path) -> None:
    # A generated repository deleted the examples and filled the file in; it
    # has an answers file, so only the check applies to it.
    answers = tmp_path / "answers.toml"
    answers.write_text('[project]\nname = "acme"\n', encoding="utf-8")
    _assert_committed_overlay(FILLED_OVERLAY, answers)


def test_the_template_overlay_keeps_its_commented_examples(tmp_path: Path) -> None:
    # Without an answers file the template is held to its examples and to
    # emptiness, so the same filled-in text fails there.
    with pytest.raises(AssertionError, match=r"# \[\[stops\]\]"):
        _assert_committed_overlay(FILLED_OVERLAY, tmp_path / "absent.toml")


COMMANDS = tomllib.loads("""\
[commands]
module = "python3 {path}"

[commands.make]
check = "bazel test //..."
research-lint = "bazel run //tools/research:lint -- {DOC}"
sanitize-cpp = "bazel test --config={SANITIZER:asan} //..."
openspec = "openspec {ARGS}"
""")


@pytest.mark.parametrize(
    ("line", "expected"),
    [
        ("make check", "bazel test //..."),
        (
            "make research-lint 'DOC=docs/a b.md'",
            "bazel run //tools/research:lint -- docs/a b.md",
        ),
        (
            "make openspec 'ARGS=validate --strict x'",
            "openspec validate --strict x",
        ),
        ("make check 'a b'", "bazel test //... 'a b'"),
        ("make sanitize-cpp", "bazel test --config=asan //..."),
        ("make sanitize-cpp SANITIZER=tsan", "bazel test --config=tsan //..."),
        ("make check --keep-going", "bazel test //... --keep-going"),
        ("make lint", "make lint"),
        (
            "uv run python -m tools.planning.decisions check openspec/changes/x",
            "python3 tools/planning/decisions.py check openspec/changes/x",
        ),
        ("python3 -m tools.cpp.roots", "python3 tools/cpp/roots.py"),
        ("uv run pytest tools/agents", "uv run pytest tools/agents"),
        ("bazel test //x:y", "bazel test //x:y"),
    ],
)
def test_command_maps_a_skills_command(line: str, expected: str) -> None:
    assert project_overlay.command(COMMANDS, line) == expected


def test_command_without_a_table_returns_the_line() -> None:
    for line in ("make check", "uv run python -m tools.planning.waves next x"):
        assert project_overlay.command({}, line) == line


@pytest.mark.parametrize(
    ("line", "message"),
    [
        ("make check X=1", "make check: this repository's command takes no X"),
        ("make research-lint", "make research-lint: DOC= is required here"),
    ],
)
def test_command_refuses_a_variable_it_cannot_place(line: str, message: str) -> None:
    with pytest.raises(ValueError, match=message):
        project_overlay.command(COMMANDS, line)


def test_command_subcommand(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    overlay = tmp_path / "project.toml"
    overlay.write_text(
        '[commands.make]\ncheck = "bazel test //..."\n', encoding="utf-8"
    )
    argv = ["--overlay", str(overlay), "command", "--"]
    assert project_overlay.main([*argv, "make", "check"]) == 0
    assert capsys.readouterr().out == "bazel test //...\n"
    assert project_overlay.main([*argv, "make", "check", "X=1"]) == 2
    assert "takes no X" in capsys.readouterr().err
    overlay.write_text('[commands.make]\ncheck = ""\n', encoding="utf-8")
    assert project_overlay.main([*argv, "make", "check"]) == 1


MAKEFILE = ROOT / "Makefile"
CI_SCOPES = ROOT / ".github" / "ci-scopes.toml"
CI_SCOPES_DOC = ROOT / "docs" / "development" / "ci-scopes.md"


def _make_words(text: str, name: str) -> list[str]:
    """The words of every `name` assignment, continuation lines included."""
    joined = re.sub(r"\\\n\s*", " ", text)
    words: list[str] = []
    for match in re.finditer(
        rf"^{re.escape(name)}\s*[:+?]?=(.*)$", joined, re.MULTILINE
    ):
        words.extend(match.group(1).split())
    return words


def _recipe(text: str, target: str) -> str:
    """The recipe lines of a target, tab-indented, or nothing when it has none."""
    lines = text.splitlines()
    start = next(
        (
            i
            for i, line in enumerate(lines)
            if re.match(rf"^{re.escape(target)}:", line)
        ),
        None,
    )
    if start is None:
        return ""
    recipe: list[str] = []
    for line in lines[start + 1 :]:
        if not line.startswith("\t"):
            break
        recipe.append(line)
    return "\n".join(recipe)


def test_make_test_runs_the_project_check() -> None:
    if MAKEFILE.exists():
        makefile = MAKEFILE.read_text(encoding="utf-8")
        assert "project-check" in _make_words(makefile, "PHONY")
        assert "project-check" in _make_words(makefile, "TESTS")
        assert "tools.agents.project_overlay check" in _recipe(
            makefile, "project-check"
        )
    # Whichever runner the gate uses.
    assert "project-check" in parse_steps(targets.steps_text(ROOT))["test"]
    assert "tools.agents.project_overlay check" in targets.recipe(ROOT, "project-check")
    # The CI scope is the ci-scopes module's; a repository without it has no file.
    if CI_SCOPES.exists():
        scopes = tomllib.loads(CI_SCOPES.read_text(encoding="utf-8"))
        assert "project-check" in scopes["always"]["test"]
        assert "`project-check`" in CI_SCOPES_DOC.read_text(encoding="utf-8")
