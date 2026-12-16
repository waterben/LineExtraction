"""The preference files, how a key resolves across them, and the personal file."""

from __future__ import annotations

import re
import tomllib
from pathlib import Path

import pytest

from tools.ci import targets
from tools.ci.proof import parse_steps
from tools.planning import preferences

ROOT = Path(__file__).resolve().parents[3]


def _write(path: Path, text: str) -> Path:
    path.write_text(text, encoding="utf-8")
    return path


def _mode_file(path: Path, mode: str) -> Path:
    return _write(path, f'[suggest]\nmode = "{mode}"\n')


@pytest.mark.parametrize(
    ("session", "local", "tracked", "expected"),
    [
        ("off", "normal", "aggressive", ("off", "session")),
        (None, "normal", "aggressive", ("normal", "local")),
        (None, None, "normal", ("normal", "tracked")),
        (None, None, None, ("aggressive", "default")),
    ],
)
def test_resolve_precedence(
    tmp_path: Path,
    session: str | None,
    local: str | None,
    tracked: str | None,
    expected: tuple[str, str],
) -> None:
    # A missing file reads as empty, so an absent local or tracked file
    # leaves its source out of the precedence rather than failing.
    local_path = tmp_path / "preferences.local.toml"
    tracked_path = tmp_path / "preferences.toml"
    if local is not None:
        _mode_file(local_path, local)
    if tracked is not None:
        _mode_file(tracked_path, tracked)
    got = preferences.resolve(
        "suggest.mode", session=session, local=local_path, tracked=tracked_path
    )
    assert got == expected


def test_committed_value_and_cli(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    # The committed registry sets aggressive; the CLI prints it tab separated.
    absent = tmp_path / "absent.toml"
    assert preferences.resolve("suggest.mode", local=absent) == (
        "aggressive",
        "tracked",
    )
    code = preferences.main(
        ["resolve", "suggest.mode", f"--local={absent}", f"--tracked={absent}"]
    )
    assert code == 0
    assert capsys.readouterr().out == "aggressive\tdefault\n"
    # A bad session value is an error, exit 2.
    bad = preferences.main(
        [
            "resolve",
            "suggest.mode",
            "--session=always",
            f"--local={absent}",
            f"--tracked={absent}",
        ]
    )
    assert bad == 2


def test_unaccepted_value_from_any_source_is_an_error(tmp_path: Path) -> None:
    # A value a higher source outranks is still validated, as change_settings does.
    local_path = _mode_file(tmp_path / "preferences.local.toml", "always")
    with pytest.raises(ValueError, match="always"):
        preferences.resolve("suggest.mode", session="off", local=local_path)


def test_personal_file_is_ignored() -> None:
    lines = (ROOT / ".gitignore").read_text(encoding="utf-8").splitlines()
    assert ".agents/preferences.local.toml" in lines


def test_check_findings(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    # The committed files, with no personal file, are clean.
    absent = tmp_path / "absent.toml"
    assert (
        preferences.check(tracked=ROOT / ".agents/preferences.toml", local=absent) == []
    )

    # A key no step declares, a table no step declares and a value the key
    # does not accept are each reported, naming the file and the key.
    unknown = _write(tmp_path / "unknown.toml", '[suggest]\nvolume = "loud"\n')
    findings = preferences.check(tracked=unknown, local=absent)
    assert len(findings) == 1, findings
    assert str(unknown) in findings[0] and "suggest.volume" in findings[0]

    table = _write(tmp_path / "table.toml", '[volume]\nloud = "x"\nquiet = "y"\n')
    findings = preferences.check(tracked=table, local=absent)
    assert len(findings) == 1, findings
    assert str(table) in findings[0] and "volume is a table" in findings[0]
    assert "volume.loud" not in findings[0]

    # A declared key that holds a table is a bad value, as the resolver says.
    held = _write(tmp_path / "held.toml", "[suggest.mode]\nx = 1\n")
    findings = preferences.check(tracked=held, local=absent)
    assert len(findings) == 1, findings
    assert "suggest.mode" in findings[0] and "is not one of" in findings[0]

    value = _write(tmp_path / "value.toml", '[suggest]\nmode = "always"\n')
    findings = preferences.check(tracked=absent, local=value)
    assert len(findings) == 1, findings
    assert str(value) in findings[0] and "suggest.mode" in findings[0]
    assert "always" in findings[0] and "aggressive, normal, off" in findings[0]

    # Both files are read, so a finding in each is reported.
    assert len(preferences.check(tracked=unknown, local=value)) == 2

    # The command prints each finding and exits 1; a file that is not valid
    # TOML exits 2 and names that file on stderr.
    assert preferences.main(["check", f"--tracked={unknown}", f"--local={absent}"]) == 1
    assert "suggest.volume" in capsys.readouterr().out
    broken = _write(tmp_path / "broken.toml", '[suggest\nmode = "off"\n')
    assert preferences.main(["check", f"--tracked={absent}", f"--local={broken}"]) == 2
    assert str(broken) in capsys.readouterr().err
    assert preferences.main(["check", f"--tracked={absent}", f"--local={absent}"]) == 0


def test_check_runs_in_the_gate() -> None:
    # The check is a phony target and a prerequisite of the target the gate
    # reaches, read the way `_prerequisites` below reads the Makefile.
    assert "preferences-check" in parse_steps(targets.steps_text(ROOT))["test"]
    makefile = ROOT / "Makefile"
    if makefile.exists():  # a repository without one maps the target instead
        text = makefile.read_text(encoding="utf-8")
        assert "preferences-check" in _prerequisites(text, ".PHONY")
        assert re.search(r"^preferences-check:", text, re.MULTILINE)


STANDING_ANSWERS = {
    "archive.spec-links": ("ask", "add", "skip"),
    "archive.commit": ("ask", "commit"),
    "walkthrough.commit": ("ask", "commit"),
    "propose.commit": ("ask", "commit"),
    "run.scope-overflow": ("ask", "narrow-and-backlog"),
}


def test_standing_answers_default_to_ask(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    absent = tmp_path / "absent.toml"
    for key, values in STANDING_ANSWERS.items():
        assert preferences.ACCEPTED[key] == values
        assert preferences.resolve(key, local=absent, tracked=absent) == (
            "ask",
            "default",
        )
    code = preferences.main(
        ["resolve", "archive.commit", f"--local={absent}", f"--tracked={absent}"]
    )
    assert code == 0
    assert capsys.readouterr().out == "ask\tdefault\n"
    # A value another key accepts is not accepted here.
    assert (
        preferences.main(
            [
                "resolve",
                "archive.commit",
                "--session=add",
                f"--local={absent}",
                f"--tracked={absent}",
            ]
        )
        == 2
    )
    # A local answer outranks the tracked one.
    local = _write(tmp_path / "local.toml", '[archive]\nspec-links = "add"\n')
    tracked = _write(tmp_path / "tracked.toml", '[archive]\nspec-links = "skip"\n')
    assert preferences.resolve("archive.spec-links", local=local, tracked=tracked) == (
        "add",
        "local",
    )
    # suggest.mode keeps its own default.
    assert preferences.resolve("suggest.mode", local=absent, tracked=absent) == (
        "aggressive",
        "default",
    )


def test_committed_file_asks_every_standing_answer() -> None:
    committed = tomllib.loads(
        (ROOT / ".agents/preferences.toml").read_text(encoding="utf-8")
    )
    for key in STANDING_ANSWERS:
        assert preferences.lookup(committed, key) == "ask", key
    absent = ROOT / "does-not-exist.toml"
    for key in STANDING_ANSWERS:
        assert preferences.resolve(key, local=absent) == ("ask", "tracked")


def test_every_key_names_an_existing_declaring_file() -> None:
    assert set(preferences.DECLARED_IN) == set(preferences.ACCEPTED)
    assert set(preferences.ACCEPTED) == set(preferences.DEFAULTS)
    for key, declared in preferences.DECLARED_IN.items():
        assert (ROOT / declared).is_file(), (key, declared)


def test_check_rejects_a_declared_key_that_would_cover_a_push(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    absent = tmp_path / "absent.toml"
    assert preferences.check(tracked=absent, local=absent) == []

    # A key that names a push, a pull request, a merge, a credential, a
    # never-commit path, a gate or a prerequisite is reported by name, saying
    # no standing answer covers it, whatever separator spells the term.
    for key in (
        "archive.push",
        "ship.pull-request",
        "ship.pull_request",
        "ship.PullRequest",
        "archive.merge",
        "ship.automerge",
        "ship.autopush",
        "run.credential",
        "run.never-commit",
        "run.gate",
        "propose.prerequisite",
    ):
        with monkeypatch.context() as patch:
            patch.setitem(preferences.ACCEPTED, key, ("ask", "yes"))
            patch.setitem(preferences.DEFAULTS, key, "ask")
            findings = preferences.check(tracked=absent, local=absent)
            assert len(findings) == 1, (key, findings)
            assert key in findings[0], findings
            assert "no standing answer covers it" in findings[0], findings

    # An accepted value that names one is reported with its key and value.
    with monkeypatch.context() as patch:
        patch.setitem(
            preferences.ACCEPTED, "propose.commit", ("ask", "commit", "commit-and-push")
        )
        findings = preferences.check(tracked=absent, local=absent)
        assert len(findings) == 1, findings
        assert "propose.commit" in findings[0]
        assert "commit-and-push" in findings[0]
        assert "no standing answer covers it" in findings[0]
        # The command reports it and exits 1, so the gate fails.
        code = preferences.main(["check", f"--tracked={absent}", f"--local={absent}"])
        assert code == 1
        assert "commit-and-push" in capsys.readouterr().out

    # A word that only contains a term's letters is not one: delegate is not a gate.
    with monkeypatch.context() as patch:
        patch.setitem(preferences.ACCEPTED, "run.delegate", ("ask", "yes"))
        patch.setitem(preferences.DEFAULTS, "run.delegate", "ask")
        assert preferences.check(tracked=absent, local=absent) == []


def test_registry_names_no_forbidden_term(tmp_path: Path) -> None:
    # The committed registry, keys and accepted values, names none of the
    # terms, read here from the list itself rather than from the check, by the
    # rule the module documents: a term matches anywhere, separators ignored,
    # except `gate`, which matches only at the start of a word.
    terms = (
        "push",
        "pull request",
        "merge",
        "credential",
        "never-commit",
        "gate",
        "prerequisite",
    )
    for key, values in preferences.ACCEPTED.items():
        for text in (key, *values):
            words = re.sub(r"(?<=[a-z])(?=[A-Z])", " ", text).lower()
            joined = re.sub(r"[^a-z]+", "", words)
            for term in terms:
                bare = re.sub(r"[^a-z]+", "", term)
                if term == "gate":
                    found = re.search(r"(?<![a-z])gate", words) is not None
                else:
                    found = bare in joined
                assert not found, (key, text, term)
    absent = tmp_path / "absent.toml"
    assert preferences.check(tracked=absent, local=absent) == []


def test_list_prints_every_key(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    absent = tmp_path / "absent.toml"
    local = _write(tmp_path / "local.toml", '[archive]\ncommit = "commit"\n')
    tracked = _mode_file(tmp_path / "tracked.toml", "normal")
    code = preferences.main(["list", f"--local={local}", f"--tracked={tracked}"])
    assert code == 0
    lines = capsys.readouterr().out.splitlines()
    assert [line.split("\t")[0] for line in lines] == list(preferences.ACCEPTED)
    rows = {line.split("\t")[0]: tuple(line.split("\t")[1:]) for line in lines}
    assert rows["suggest.mode"] == ("normal", "tracked")
    assert rows["archive.commit"] == ("commit", "local")
    assert rows["run.scope-overflow"] == ("ask", "default")
    assert all(len(line.split("\t")) == 3 for line in lines)
    # With no file at all every key reads its default.
    assert preferences.main(["list", f"--local={absent}", f"--tracked={absent}"]) == 0
    defaults = capsys.readouterr().out.splitlines()
    assert defaults == [
        f"{key}\t{preferences.DEFAULTS[key]}\tdefault" for key in preferences.ACCEPTED
    ]
    # A value a key does not accept is an error, as it is for resolve.
    bad = _write(tmp_path / "bad.toml", '[archive]\ncommit = "push"\n')
    assert preferences.main(["list", f"--local={bad}", f"--tracked={absent}"]) == 2
    # A session value is per key, so list takes none, and takes no key.
    with pytest.raises(SystemExit) as refused:
        preferences.main(["list", "--session=ask"])
    assert refused.value.code == 2
    with pytest.raises(SystemExit) as keyed:
        preferences.main(["list", "archive.commit"])
    assert keyed.value.code == 2


def test_record_names_the_key_and_file(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    absent = tmp_path / "absent.toml"
    (tmp_path / ".agents").mkdir()
    local = _write(
        tmp_path / ".agents/preferences.local.toml", '[archive]\ncommit = "commit"\n'
    )
    args = ["record", "archive.commit", f"--local={local}", f"--tracked={absent}"]
    assert preferences.main(args) == 0
    assert capsys.readouterr().out == (
        f"standing answer `archive.commit` = `commit` (`{local}`)\n"
    )
    # A key that resolves to ask prints nothing and still succeeds.
    assert preferences.main(["record", "archive.spec-links", f"--local={local}"]) == 0
    assert capsys.readouterr().out == ""
    # "don't commit" in the session outranks a commit answer, so nothing prints.
    assert preferences.main([*args, "--session=ask"]) == 0
    assert capsys.readouterr().out == ""
    # A session value is named as the session, not as a file.
    assert preferences.main([*args[:2], "--session=commit", f"--local={absent}"]) == 0
    assert capsys.readouterr().out == (
        "standing answer `archive.commit` = `commit` (stated this session)\n"
    )
    # A file under the repository is named relative to its root.
    assert preferences.main(["record", "suggest.mode", f"--local={absent}"]) == 0
    assert capsys.readouterr().out == (
        "standing answer `suggest.mode` = `aggressive` (`.agents/preferences.toml`)\n"
    )
    # A value no source accepts, and an unknown key, are errors; a key is required.
    assert preferences.main([*args[:2], "--session=add", f"--local={absent}"]) == 2
    assert preferences.main(["record", "archive.push"]) == 2
    with pytest.raises(SystemExit) as missing:
        preferences.main(["record"])
    assert missing.value.code == 2


def test_the_guide_carries_the_keys() -> None:
    """The agent tooling guide prints a table of the keys. A document that
    states a setting is held to the file that defines it, so the table is
    compared row by row rather than trusted."""
    guide = (ROOT / "docs/development/agent-tooling.md").read_text(encoding="utf-8")
    table = guide.split("| Key | Values | Default | Declared in |", 1)[1]
    rows: dict[str, list[str]] = {}
    for line in table.splitlines()[2:]:
        if not line.startswith("|"):
            break
        cells = [cell.strip() for cell in line.strip("|").split("|")]
        rows[cells[0].strip("`")] = cells[1:]
    assert set(rows) == set(preferences.ACCEPTED)
    for key, (values, default, declared) in rows.items():
        assert values == ", ".join(f"`{v}`" for v in preferences.ACCEPTED[key]), key
        assert default == f"`{preferences.DEFAULTS[key]}`", key
        link = re.fullmatch(r"\[`[^`]+`\]\(\.\./\.\./(.+)\)", declared)
        assert link and link.group(1) == preferences.DECLARED_IN[key], (key, declared)


def test_remember_writes_the_local_file(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    tracked = _mode_file(tmp_path / "tracked.toml", "normal")
    tracked_before = tracked.read_bytes()

    # A missing local file is created, holding the table and the one answer.
    local = tmp_path / "local.toml"
    args = ["remember", "archive.spec-links", "add"]
    assert preferences.main([*args, f"--local={local}", f"--tracked={tracked}"]) == 0
    assert local.read_text(encoding="utf-8") == '[archive]\nspec-links = "add"\n'
    # The confirmation names the key, the value and the file; the tracked
    # file is never written.
    out = capsys.readouterr().out
    assert "archive.spec-links" in out and "add" in out and str(local) in out
    assert tracked.read_bytes() == tracked_before
    assert preferences.resolve("archive.spec-links", local=local, tracked=tracked) == (
        "add",
        "local",
    )

    # A table that exists gets the key after its last line; a comment, a blank
    # line and another table survive byte for byte.
    local = _write(
        tmp_path / "keep.toml",
        '# my answers\n[suggest]\nmode = "off"\n\n[archive]\n'
        'commit = "commit"  # always\n\n[run]\nscope-overflow = "ask"\n',
    )
    assert preferences.main([*args, f"--local={local}", f"--tracked={tracked}"]) == 0
    assert local.read_text(encoding="utf-8") == (
        '# my answers\n[suggest]\nmode = "off"\n\n[archive]\n'
        'commit = "commit"  # always\nspec-links = "add"\n\n[run]\n'
        'scope-overflow = "ask"\n'
    )

    # A key that is already set has its value replaced in place, keeping the
    # rest of the line.
    again = ["remember", "archive.commit", "ask"]
    assert preferences.main([*again, f"--local={local}", f"--tracked={tracked}"]) == 0
    assert 'commit = "ask"  # always\n' in local.read_text(encoding="utf-8")
    assert preferences.resolve("archive.commit", local=local, tracked=tracked) == (
        "ask",
        "local",
    )
    assert preferences.resolve("suggest.mode", local=local, tracked=tracked) == (
        "off",
        "local",
    )

    # A new table is appended after the last line, whether or not that line
    # ends with a newline.
    bare = _write(tmp_path / "bare.toml", '[suggest]\nmode = "off"')
    walk = ["remember", "walkthrough.commit", "commit"]
    assert preferences.main([*walk, f"--local={bare}", f"--tracked={tracked}"]) == 0
    assert bare.read_text(encoding="utf-8") == (
        '[suggest]\nmode = "off"\n\n[walkthrough]\ncommit = "commit"\n'
    )
    assert tracked.read_bytes() == tracked_before


def test_remember_refuses_a_bad_value(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    absent = tmp_path / "absent.toml"
    present = _write(
        tmp_path / "present.toml", '# kept\n[archive]\ncommit = "commit"\n'
    )
    before = present.read_bytes()
    refused = [
        # an unknown key, and a value the key does not accept, which includes
        # a value only another key accepts
        ["remember", "archive.push", "commit"],
        ["remember", "archive.commit", "always"],
        ["remember", "archive.commit", "add"],
        ["remember", "suggest.mode", "ask"],
    ]
    for argv in refused:
        for target in (absent, present):
            code = preferences.main([*argv, f"--local={target}"])
            assert code == 2, argv
            assert argv[1] in capsys.readouterr().err
        # Nothing was written: a missing file stays missing and a file that
        # exists is byte-identical.
        assert not absent.exists(), argv
        assert present.read_bytes() == before, argv

    # A file that is not valid TOML, and a key the file already defines in a
    # form the edit cannot extend, are refused and left alone.
    broken = _write(tmp_path / "broken.toml", '[archive\ncommit = "commit"\n')
    dotted = _write(tmp_path / "dotted.toml", 'archive.commit = "commit"\n')
    inline = _write(tmp_path / "inline.toml", 'archive = { commit = "commit" }\n')
    for path in (broken, dotted, inline):
        kept = path.read_bytes()
        argv = ["remember", "archive.spec-links", "add", f"--local={path}"]
        assert preferences.main(argv) == 2, path
        assert str(path) in capsys.readouterr().err, path
        assert path.read_bytes() == kept, path

    # The command takes a key and a value, and no session value.
    with pytest.raises(SystemExit) as no_value:
        preferences.main(["remember", "archive.commit"])
    assert no_value.value.code == 2
    with pytest.raises(SystemExit) as session:
        preferences.main(["remember", "archive.commit", "commit", "--session=ask"])
    assert session.value.code == 2
    with pytest.raises(SystemExit) as extra:
        preferences.main(["resolve", "archive.commit", "commit"])
    assert extra.value.code == 2


def test_remember_keeps_a_link_and_line_endings(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    # A local file linked from elsewhere stays a link, and its target takes
    # the answer.
    target = _write(tmp_path / "shared.toml", '[archive]\ncommit = "ask"\n')
    link = tmp_path / "link.toml"
    link.symlink_to(target)
    assert (
        preferences.main(["remember", "archive.commit", "commit", f"--local={link}"])
        == 0
    )
    assert link.is_symlink()
    assert preferences.lookup(preferences.load(target), "archive.commit") == "commit"

    # A file with CRLF line endings keeps them on every line it had.
    crlf = tmp_path / "crlf.toml"
    crlf.write_bytes(b'# kept\r\n[archive]\r\ncommit = "ask"\r\n')
    assert (
        preferences.main(["remember", "archive.commit", "commit", f"--local={crlf}"])
        == 0
    )
    assert crlf.read_bytes() == b'# kept\r\n[archive]\r\ncommit = "commit"\r\n'

    # A line the edit cannot take is refused, naming the file, and the file
    # is left as it was.
    odd = _write(tmp_path / "odd.toml", "[archive]\ncommit = true\n")
    before = odd.read_bytes()
    capsys.readouterr()
    assert (
        preferences.main(["remember", "archive.commit", "commit", f"--local={odd}"])
        == 2
    )
    assert str(odd) in capsys.readouterr().err
    assert odd.read_bytes() == before


def _prerequisites(makefile: str, target: str) -> list[str]:
    """The prerequisites of `target` in `makefile`, with continuation lines
    joined and each `$(VAR)` reference expanded from its `VAR :=` or
    `VAR =` definition and its `VAR +=` additions, so a gate written as
    `test: $(TESTS)` reads the same as one listing its targets inline."""
    joined = makefile.replace("\\\n", " ")
    variables: dict[str, str] = {}
    # Blanks, not \s: an empty definition such as `BUILD :=` would otherwise
    # take the next line as its value, and that line's own definition with it.
    for name, operator, value in re.findall(
        r"^([A-Za-z_][A-Za-z0-9_]*)[ \t]*(\+=|:=|=)[ \t]*(.*)$", joined, re.MULTILINE
    ):
        prior = variables.get(name, "") if operator == "+=" else ""
        variables[name] = f"{prior} {value}"
    line = re.search(rf"^{re.escape(target)}:(?!=)(.*)$", joined, re.MULTILINE)
    assert line is not None, f"the Makefile has no {target} target"
    words = line.group(1).split("##", 1)[0].split()
    expanded: list[str] = []
    while words:
        word = words.pop(0)
        reference = re.fullmatch(r"\$\(([A-Za-z_][A-Za-z0-9_]*)\)", word)
        if reference:
            words[:0] = variables.get(reference.group(1), "").split()
        else:
            expanded.append(word)
    return expanded
