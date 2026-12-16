"""The workflow registry and the check that holds it."""

from __future__ import annotations

import tomllib
from pathlib import Path

import pytest

from tools.ci import targets
from tools.ci.proof import parse_steps
from tools.planning import change_settings, workflow

ROOT = Path(__file__).resolve().parents[3]
REGISTRY = ROOT / ".agents/workflow.toml"
SCHEMAS = ROOT / "openspec/schemas"
# A generated repository records its selection here; there `init` or
# `/opsx:configure` may have chosen another default than the template's.
IN_TEMPLATE = not (ROOT / ".agents/selection.toml").exists()

GOOD = """\
default = "standard"

[workflows.fast]
description = "Proof of concept."
schema = "poc"
loop = "none"
autonomy = "unattended"
testing = "test-after"
refine = "off"
profile = "economy"

[workflows.standard]
description = "Review each work package."
schema = "lean"
loop = "per-wp"
autonomy = "unattended"
testing = "tdd"
profile = "guarded"

[workflows.strict]
description = "Review each task."
schema = "strict"
loop = "per-task"
autonomy = "supervised"
testing = "tdd"
profile = "best"

[commands.plan]
implement = "openspec-apply"
"""


def _findings(text: str) -> list[str]:
    return workflow.check(tomllib.loads(text), SCHEMAS)


def test_committed_tiers() -> None:
    registry = workflow.load(REGISTRY)
    assert workflow.check(registry, SCHEMAS) == []
    assert list(registry["workflows"]) == ["fast", "standard", "strict"]
    if IN_TEMPLATE:
        assert registry["default"] == "fast"
    fast, standard, strict = (
        registry["workflows"][name] for name in ("fast", "standard", "strict")
    )
    assert (fast["schema"], fast["loop"], fast["autonomy"]) == (
        "poc",
        "per-wp",
        "unattended",
    )
    assert fast["testing"] == "test-after"
    assert fast["refine"] == "off"
    assert (standard["schema"], standard["loop"], standard["autonomy"]) == (
        "lean",
        "per-wp",
        "unattended",
    )
    assert standard["testing"] == "tdd"
    assert (strict["schema"], strict["loop"], strict["autonomy"]) == (
        "strict",
        "per-task",
        "supervised",
    )
    assert strict["testing"] == "tdd"
    assert [registry["workflows"][n]["profile"] for n in registry["workflows"]] == [
        "balanced",
        "balanced",
        "best",
    ]
    assert all("commands" not in flow for flow in registry["workflows"].values())


def test_optional_settings() -> None:
    assert _findings(GOOD) == []
    extra = GOOD.replace(
        'testing = "test-after"\nrefine = "off"\n',
        'testing = "test-after"\nrefine = "off"\nparallel = 2\n',
    )
    assert _findings(extra) == []


def test_broken_registry() -> None:
    unknown_default = _findings(
        GOOD.replace('default = "standard"', 'default = "kanban"')
    )
    assert any("default" in f and "kanban" in f for f in unknown_default)

    no_default = _findings(GOOD.replace('default = "standard"\n', ""))
    assert any("default" in f for f in no_default)

    typo = _findings(GOOD.replace('default = "standard"', 'defualt = "standard"'))
    assert any("unknown top-level key" in f and "defualt" in f for f in typo)

    for tier, marker in (
        ("fast", "[workflows.fast]"),
        ("standard", "[workflows.standard]"),
        ("strict", "[workflows.strict]"),
    ):
        head, rest = GOOD.split(marker)
        tail = rest.split("\n\n", 1)[1]
        missing = _findings(head + tail)
        assert any(f"workflow {tier}" in f and "missing" in f for f in missing), tier

    weekly = _findings(GOOD.replace('loop = "per-task"', 'loop = "weekly"'))
    assert any("workflow strict" in f and "loop" in f and "weekly" in f for f in weekly)

    color = _findings(
        GOOD.replace(
            'testing = "tdd"\nprofile = "best"', 'testing = "tdd"\ncolor = "blue"'
        )
    )
    assert any("workflow strict" in f and "color" in f for f in color)

    schema = _findings(GOOD.replace('schema = "lean"', 'schema = "strict-ish"', 1))
    assert any("workflow standard" in f and "schema" in f for f in schema)

    no_description = _findings(GOOD.replace('description = "Review each task."\n', ""))
    assert any("workflow strict" in f and "description" in f for f in no_description)

    for value in ("0", '"two"', "true"):
        found = _findings(
            GOOD.replace('refine = "off"\n', f'refine = "off"\nparallel = {value}\n')
        )
        assert any("workflow fast" in f and "parallel" in f for f in found), value

    # A person asks for a full-unattended run per change; no tier does.
    granted = _findings(
        GOOD.replace('autonomy = "supervised"', 'autonomy = "full-unattended"')
    )
    assert any("workflow strict" in f and "full-unattended" in f for f in granted)

    for key, value in (
        ("autonomy", "sometimes"),
        ("testing", "later"),
        ("refine", "maybe"),
    ):
        registry = tomllib.loads(GOOD)
        registry["workflows"]["standard"][key] = value
        found = workflow.check(registry, SCHEMAS)
        assert any("workflow standard" in f and key in f and value in f for f in found)


def test_grants_checked() -> None:
    """A workflow may grant hard-stop classes by default. The check holds the
    value to a list of grantable classes, naming the workflow on each finding."""
    granted = GOOD.replace(
        'profile = "guarded"\n',
        'profile = "guarded"\ngrants = ["toolchain", "scope"]\n',
    )
    assert _findings(granted) == []

    for value, fragment in (
        ('"toolchain"', "not a list"),
        ('["toolchain", 1]', "not a list"),
        ('["sometimes"]', "unknown grant 'sometimes'"),
        ('["credential"]', "never grantable"),
        ('["scope", "scope"]', "'scope' is listed twice"),
    ):
        found = _findings(
            GOOD.replace(
                'profile = "guarded"\n', f'profile = "guarded"\ngrants = {value}\n'
            )
        )
        assert any(
            "workflow standard" in f and "grants" in f and fragment in f for f in found
        ), value


def test_committed_registry_grants_nothing() -> None:
    registry = workflow.load(REGISTRY)
    for name in ("fast", "standard", "strict"):
        assert registry["workflows"][name].get("grants") == []


def test_commands(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """The registry's top-level `[commands.<group>]` table maps command names
    to skills, and `commands` lists them for the adapter generator under the
    group's name."""
    registry = workflow.load(REGISTRY)
    assert registry["commands"]["plan"] == {
        "proposal": "write-proposal",
        "plan": "openspec-propose",
        "refine": "openspec-refine",
        "implement": "openspec-apply",
        "review": "openspec-verify",
        "archive": "openspec-archive",
    }
    assert workflow.check(registry, SCHEMAS) == []

    # The listing the generator reads: group, command, skill.
    assert workflow.main(["commands"]) == 0
    lines = capsys.readouterr().out.splitlines()
    assert "plan\timplement\topenspec-apply" in lines
    assert len(lines) == 6
    empty = tmp_path / "workflow.toml"
    empty.write_text(GOOD.split("[commands.plan]")[0], encoding="utf-8")
    assert workflow.main(["commands", "--registry", str(empty)]) == 0
    assert capsys.readouterr().out == ""


def test_profile_and_commands_checked() -> None:
    """A tier's profile is held to the models registry and its `decisions` to
    the two statuses; a command table is top-level, and each command names a
    skill that exists and a name a command can carry."""
    assert _findings(GOOD) == []

    cheapest = _findings(GOOD.replace('profile = "best"', 'profile = "cheapest"'))
    assert any(
        "workflow strict" in f and "profile" in f and "cheapest" in f for f in cheapest
    )
    not_text = _findings(GOOD.replace('profile = "best"', "profile = 3"))
    assert any("workflow strict" in f and "profile" in f for f in not_text)

    decided = _findings(
        GOOD.replace('refine = "off"\n', 'refine = "off"\ndecisions = "defaulted"\n')
    )
    assert decided == []
    maybe = _findings(
        GOOD.replace('refine = "off"\n', 'refine = "off"\ndecisions = "maybe"\n')
    )
    assert any(
        "workflow fast" in f and "decisions" in f and "maybe" in f for f in maybe
    )

    missing = _findings(GOOD.replace('"openspec-apply"', '"openspec-shipit"'))
    assert any(
        "commands plan" in f and "implement" in f and "openspec-shipit" in f
        for f in missing
    )
    badly_named = _findings(GOOD.replace("implement =", '"Do It" ='))
    assert any("plan" in f and "Do It" in f and "lowercase" in f for f in badly_named)
    capital = _findings(GOOD.replace("[commands.plan]", "[commands.Plan]"))
    assert any("Plan" in f and "lowercase" in f for f in capital)
    inside = _findings(
        GOOD.replace(
            'profile = "guarded"\n',
            'profile = "guarded"\n\n[workflows.standard.commands]\ngo = "openspec-apply"\n',
        )
    )
    assert any("workflow standard" in f and "commands" in f for f in inside)
    opsx = _findings(GOOD.replace("[commands.plan]", "[commands.opsx]"))
    assert any("opsx" in f and "reserved" in f for f in opsx)
    not_a_table = _findings(
        GOOD.replace("[commands.plan]\nimplement", "[commands]\nplan = 1\nimplement")
    )
    assert any("commands" in f and "plan" in f for f in not_a_table)
    clash = _findings(
        GOOD
        + '\n[commands.a-b]\nc = "openspec-apply"\n'
        + '\n[commands.a]\nb-c = "openspec-apply"\n'
    )
    assert any("a-b-c.prompt.md" in f for f in clash)


def test_aliases_are_not_tiers() -> None:
    """`plan` and `poc` are aliases of the tiers and `spec` is refused, so a
    table named after one is reported, and `default` may name an alias."""
    aliased = _findings(
        GOOD + '\n[workflows.plan]\ndescription = "x"\nschema = "lean"\n'
    )
    assert any(
        "workflow plan" in f and "alias" in f and "standard" in f for f in aliased
    )
    poc = _findings(GOOD + '\n[workflows.poc]\ndescription = "x"\nschema = "poc"\n')
    assert any("workflow poc" in f and "alias" in f and "fast" in f for f in poc)
    spec = _findings(GOOD + '\n[workflows.spec]\ndescription = "x"\nschema = "lean"\n')
    assert any("workflow spec" in f and "loop: per-task" in f for f in spec)
    assert _findings(GOOD.replace('default = "standard"', 'default = "plan"')) == []
    refused = _findings(GOOD.replace('default = "standard"', 'default = "spec"'))
    assert any("default" in f and "loop: per-task" in f for f in refused)


def test_list_names_every_tier(capsys: pytest.CaptureFixture[str]) -> None:
    """`list` prints one tab-separated line per tier: name, schema, cadence,
    level and profile, `-` for a value the tier leaves out, and marks the
    default."""
    assert workflow.main(["list"]) == 0
    rows = [line.split("\t") for line in capsys.readouterr().out.splitlines()]
    registry = workflow.load(REGISTRY)
    assert [row[0] for row in rows] == ["fast", "standard", "strict"]
    assert rows[0][:5] == ["fast", "poc", "per-wp", "unattended", "balanced"]
    assert rows[1][:5] == ["standard", "lean", "per-wp", "unattended", "balanced"]
    assert rows[2][:5] == ["strict", "strict", "per-task", "supervised", "best"]
    marked = [row[0] for row in rows if row[5:] == ["default"]]
    assert marked == [registry["default"]]


def test_list_marks_gaps_and_alias_default(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    registry = tmp_path / "workflow.toml"
    registry.write_text(
        GOOD.replace('autonomy = "unattended"\ntesting = "tdd"', 'testing = "tdd"')
        .replace('loop = "per-wp"\n', "")
        .replace('profile = "guarded"\n', "")
        .replace('default = "standard"', 'default = "plan"'),
        encoding="utf-8",
    )
    assert workflow.main(["list", "--registry", str(registry)]) == 0
    rows = {
        line.split("\t")[0]: line.split("\t")
        for line in capsys.readouterr().out.splitlines()
    }
    assert rows["standard"] == ["standard", "lean", "-", "-", "-", "default"]
    assert rows["fast"][5:] == []


def _change(tmp_path: Path, config: str) -> Path:
    folder = tmp_path / "change"
    folder.mkdir()
    (folder / ".openspec.yaml").write_text(config, encoding="utf-8")
    return folder


def _write(
    tmp_path: Path, tier: str, folder: Path, *flags: str, registry: str = GOOD
) -> int:
    path = tmp_path / "registry.toml"
    path.write_text(registry, encoding="utf-8")
    return workflow.main(["write", tier, str(folder), "--registry", str(path), *flags])


def test_write_tier(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """`write` puts a tier's `workflow:` and `profile:` lines into the change,
    replacing any already there and keeping every other line, adds
    `decisions:` and `grants:` only where asked, and refuses what it cannot
    honor without touching the file."""
    config = "schema: lean\ncreated: 2026-11-20\nworkflow: strict\nloop: batch\n"
    folder = _change(tmp_path, config)
    assert _write(tmp_path, "standard", folder) == 0
    lines = (folder / ".openspec.yaml").read_text(encoding="utf-8").splitlines()
    assert lines == [
        "schema: lean",
        "created: 2026-11-20",
        "workflow: standard",
        "loop: batch",
        "profile: guarded",
    ]
    # Writing again changes nothing: one line each, no loop or autonomy added.
    assert _write(tmp_path, "standard", folder) == 0
    again = (folder / ".openspec.yaml").read_text(encoding="utf-8").splitlines()
    assert again == lines

    # The decisions flag adds the line; without it the line is left alone.
    assert _write(tmp_path, "standard", folder, "--decisions=defaulted") == 0
    text = (folder / ".openspec.yaml").read_text(encoding="utf-8")
    assert text.count("decisions: defaulted") == 1
    assert _write(tmp_path, "standard", folder) == 0
    assert "decisions: defaulted" in (folder / ".openspec.yaml").read_text("utf-8")
    assert change_settings.resolve_decisions(folder) == ("defaulted", "change")

    # A tier's own decisions and grants are written; the flag replaces the
    # tier's decisions; an empty or absent grants leaves a line as it was.
    rich = GOOD.replace(
        'profile = "guarded"\n',
        'profile = "guarded"\ndecisions = "defaulted"\ngrants = ["toolchain", "scope"]\n',
    )
    granted_dir = tmp_path / "g"
    granted_dir.mkdir()
    granted = _change(granted_dir, "schema: lean\ngrants: [scope]\n")
    assert _write(tmp_path, "standard", granted, registry=rich) == 0
    out = (granted / ".openspec.yaml").read_text(encoding="utf-8").splitlines()
    assert "grants: [toolchain, scope]" in out and "decisions: defaulted" in out
    assert _write(tmp_path, "standard", granted, "--decisions=open", registry=rich) == 0
    assert "decisions: open" in (granted / ".openspec.yaml").read_text("utf-8")
    keep = tmp_path / "keep"
    keep.mkdir()
    kept = _change(keep, "schema: lean\ngrants: [scope]\n")
    assert _write(tmp_path, "standard", kept) == 0
    assert "grants: [scope]" in (kept / ".openspec.yaml").read_text("utf-8")

    # The old names are written under the tier's name.
    plain = tmp_path / "plain"
    plain.mkdir()
    old = _change(plain, "schema: lean\n")
    assert _write(tmp_path, "plan", old) == 0
    assert "workflow: standard" in (old / ".openspec.yaml").read_text("utf-8")
    fast = tmp_path / "fastdir"
    fast.mkdir()
    poc = _change(fast, "schema: poc\nskip_specs: true\n")
    assert _write(tmp_path, "poc", poc) == 0
    text = (poc / ".openspec.yaml").read_text("utf-8")
    assert "workflow: fast" in text and "profile: economy" in text
    capsys.readouterr()

    # Refusals exit non-zero and leave the file as it was.
    for sub, tier, flags, fragments in (
        ("mismatch", "strict", (), ("strict", "lean")),
        ("unknown", "kanban", (), ("kanban", "fast, standard, strict")),
        ("spec", "spec", (), ("loop: per-task",)),
        ("flag", "standard", ("--decisions=maybe",), ("maybe",)),
    ):
        holder = tmp_path / sub
        holder.mkdir()
        target = _change(holder, "schema: lean\n")
        assert _write(tmp_path, tier, target, *flags) != 0, sub
        assert (target / ".openspec.yaml").read_text("utf-8") == "schema: lean\n"
        err = capsys.readouterr().err
        assert all(fragment in err for fragment in fragments), (sub, err)
    missing = tmp_path / "missing"
    missing.mkdir()
    assert _write(tmp_path, "standard", missing) != 0
    assert ".openspec.yaml" in capsys.readouterr().err


def test_presets_are_gone() -> None:
    """The tiers replaced the presets: neither the registry, its tool nor its
    gate target exists, and no scope or module list names them."""
    assert not (ROOT / ".agents/presets.toml").exists()
    assert not (ROOT / "tools/planning/presets.py").exists()
    assert not (ROOT / "tools/planning/tests/test_presets.py").exists()
    for path in (
        "Makefile",
        ".agents/project.toml",
        ".github/ci-scopes.toml",
        "docs/development/ci-scopes.md",
        "tools/scaffold/modules/openspec.toml",
    ):
        if not (ROOT / path).is_file():
            continue  # a selection without the scoped-CI module has no such file
        text = (ROOT / path).read_text(encoding="utf-8")
        assert "presets-check" not in text, path
        assert ".agents/presets.toml" not in text, path
    assert "workflow-check" in parse_steps(targets.steps_text(ROOT))["test"]


def test_cli(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    assert workflow.main(["check"]) == 0
    assert "3 workflow(s)" in capsys.readouterr().out

    broken = tmp_path / "workflow.toml"
    broken.write_text(
        GOOD.replace('default = "standard"', 'default = "kanban"'), encoding="utf-8"
    )
    assert workflow.main(["check", "--registry", str(broken)]) == 1
    assert "kanban" in capsys.readouterr().out

    garbled = tmp_path / "garbled.toml"
    garbled.write_text("default = ", encoding="utf-8")
    assert workflow.main(["check", "--registry", str(garbled)]) == 2


def test_the_guide_carries_the_registry() -> None:
    """Agent tooling's table of workflows is the registry, row by row, with
    `-` for a setting a workflow leaves to its schema's default."""
    guide = (ROOT / "docs/development/agent-tooling.md").read_text(encoding="utf-8")
    table = guide.split("| Workflow | Schema |", 1)[1].split("\n\n", 1)[0]
    rows = [line for line in table.splitlines() if line.startswith("| `")]
    expected = [
        "| "
        + " | ".join(
            f"`{value}`"
            for value in (
                name,
                *(
                    entry.get(key, "-")
                    for key in ("schema", "loop", "autonomy", "testing", "profile")
                ),
            )
        )
        + " |"
        for name, entry in workflow.load(REGISTRY)["workflows"].items()
    ]
    assert rows == expected
    # The guide names the template's default, which a generated repository
    # may since have changed in its own registry.
    assert "`fast`, the template's default" in " ".join(guide.split())


def test_the_guides_describe_the_tiers_not_the_presets() -> None:
    """The guide documents `workflow list` and `workflow write`, and neither
    it nor the task format still describes the removed presets."""
    guide = (ROOT / "docs/development/agent-tooling.md").read_text(encoding="utf-8")
    task_format = (ROOT / "docs/development/task-format.md").read_text(encoding="utf-8")
    assert "\n## Presets" not in guide
    assert "tools.planning.presets" not in guide
    assert "presets-check" not in guide
    for text in (guide, task_format):
        assert "tooling-openspec-presets" not in text
        assert "#presets" not in text
    assert "tools.planning.workflow list" in guide
    assert "tools.planning.workflow write" in guide
    flat = " ".join(guide.split())
    assert "`plan` and `poc` are aliases of `standard` and `fast`" in flat
    assert "`spec` is refused" in flat


def test_the_guide_carries_the_commands() -> None:
    """Agent tooling's table of commands is the registry's, row by row."""
    guide = (ROOT / "docs/development/agent-tooling.md").read_text(encoding="utf-8")
    table = guide.split("| Command | Skill |", 1)[1].split("\n\n", 1)[0]
    rows = [line for line in table.splitlines() if line.startswith("| `")]
    expected = [
        f"| `/{flow}:{command}` | `{skill}` |"
        for flow, command, skill in workflow.commands(workflow.load(REGISTRY))
    ]
    assert rows == expected
    flat = " ".join(guide.split())
    assert "runs the repository's default tier" in flat
    assert "passes no `--workflow`" in flat
