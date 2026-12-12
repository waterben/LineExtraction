"""The reference check: a `make` target, Bazel label or path a skill or guide
names resolves in the tree."""

from __future__ import annotations

from pathlib import Path

import pytest

from tools.agents import skill_refs

MAKEFILE = "adr-check: ## x\n\ttrue\n\n.PHONY: adr-check lint test\n"


def _tree(tmp_path: Path, files: dict[str, str]) -> list[str]:
    for name, text in files.items():
        target = tmp_path / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(text, encoding="utf-8")
    return sorted(files)


def _check(
    tmp_path: Path, files: dict[str, str], exceptions: str | None = None
) -> list[str]:
    tracked = _tree(tmp_path, {"Makefile": MAKEFILE, **files})
    listed = skill_refs.parse_exceptions(exceptions or "")
    return [str(f) for f in skill_refs.check_refs(tmp_path, tracked, listed)]


def _skill(text: str) -> dict[str, str]:
    return {".agents/skills/x/SKILL.md": text}


def test_a_missing_make_target_is_reported(tmp_path: Path) -> None:
    messages = _check(tmp_path, _skill("one\n\nRun `make old-name` now.\n"))
    assert len(messages) == 1
    assert messages[0].startswith(".agents/skills/x/SKILL.md:3:")
    assert "old-name" in messages[0]
    assert (
        _check(tmp_path / "ok", _skill("Run `make adr-check` and `make lint`.\n")) == []
    )


def test_a_make_target_in_a_fenced_block_is_checked(tmp_path: Path) -> None:
    text = "```bash\nmake -j4 gone ARGS=x\n```\n"
    assert any("gone" in m for m in _check(tmp_path, _skill(text)))


def test_a_missing_bazel_package_is_reported(tmp_path: Path) -> None:
    files = {"native/a/BUILD.bazel": "", **_skill("`//native/a:t`, `//native/b:t`\n")}
    messages = _check(tmp_path, files)
    assert len(messages) == 1 and "//native/b" in messages[0]


def test_a_label_with_a_trailing_slash_names_a_directory(tmp_path: Path) -> None:
    files = {"native/a/BUILD.bazel": "", **_skill("`//native/` and `//gone/`\n")}
    messages = _check(tmp_path, files)
    assert len(messages) == 1 and "//gone/" in messages[0]


def test_a_missing_path_is_reported(tmp_path: Path) -> None:
    files = {"tools/real.py": "", **_skill("`tools/real.py` and `tools/gone/run.py`\n")}
    messages = _check(tmp_path, files)
    assert len(messages) == 1 and "tools/gone/run.py" in messages[0]


def test_a_directory_and_a_suffix_resolve(tmp_path: Path) -> None:
    files = {
        "tools/dir/real.py": "",
        **_skill(
            "`tools/dir/`, `tools/dir`, `tools/dir/real.py::test_x`, `tools/dir/real.py:12`\n"
        ),
    }
    assert _check(tmp_path, files) == []


def test_placeholders_local_files_and_outputs_pass(tmp_path: Path) -> None:
    text = (
        "`tools/<name>/run.py` `tools/*.py` `tools/{a,b}` `tools/$X/y`\n"
        "`tools/models.local.toml` `tools/web/dist/` `tools/node_modules/x`\n"
        "`origin/main` `src/` `docs/internal/market.md` `docs/planning/x.md`\n"
    )
    files = {"tools/keep.py": "", "docs/keep.md": "", **_skill(text)}
    assert _check(tmp_path, files) == []


def test_a_listed_exception_passes(tmp_path: Path) -> None:
    files = {"tools/keep.py": "", **_skill("`tools/x/report.py`\n")}
    assert _check(tmp_path, files)
    listed = ".agents/skills/x/SKILL.md: tools/x/report.py\n"
    assert _check(tmp_path / "ok", files, listed) == []


def test_only_skills_and_guides_are_read(tmp_path: Path) -> None:
    files = {
        "tools/keep.py": "",
        "openspec/specs/a/spec.md": "`tools/gone.py` `make gone`\n",
        "docs/proposals/p.md": "`tools/gone.py`\n",
        "docs/development/guide.md": "`tools/gone.py`\n",
        "AGENTS.md": "`make gone`\n",
    }
    messages = _check(tmp_path, files)
    assert {m.split(":")[0] for m in messages} == {
        "docs/development/guide.md",
        "AGENTS.md",
    }


def test_a_generated_repository_is_not_checked(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    files = {".agents/selection.toml": "", **_skill("`make gone`\n")}
    _tree(tmp_path, {"Makefile": MAKEFILE, **files})
    assert (
        skill_refs.main(["--root", str(tmp_path), "--files", *files, "Makefile"]) == 0
    )
    assert "generated repository" in capsys.readouterr().out


def test_a_generated_repository_with_mapped_commands_checks_its_targets(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    # A repository that maps its commands promises every make target its skills
    # name runs there: through the Makefile or through the map.
    overlay = '[commands.make]\ncheck = "bazel test //..."\n'
    files = {
        ".agents/selection.toml": "",
        ".agents/project.toml": overlay,
        **_skill("Run `make check`, then `make adr-check`, then `make gone`.\n"),
        "docs/guide.md": "`make elsewhere`\n",
    }
    _tree(tmp_path, {"Makefile": MAKEFILE, **files})
    argv = ["--root", str(tmp_path), "--files", *files, "Makefile"]
    assert skill_refs.main(argv) == 1
    err = capsys.readouterr().err
    assert "make gone" in err and "[commands.make]" in err
    assert "make check" not in err and "elsewhere" not in err
    (tmp_path / ".agents/skills/x/SKILL.md").write_text(
        "`make check`\n", encoding="utf-8"
    )
    (tmp_path / "Makefile").unlink()
    files_now = [f for f in argv[4:] if f != "Makefile"]
    assert skill_refs.main(["--root", str(tmp_path), "--files", *files_now]) == 0
    assert "defined or mapped" in capsys.readouterr().out


def test_the_command_line_reports_and_exits(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    _tree(tmp_path, {"Makefile": MAKEFILE, **_skill("`make gone`\n")})
    assert (
        skill_refs.main(
            [
                "--root",
                str(tmp_path),
                "--files",
                ".agents/skills/x/SKILL.md",
                "Makefile",
            ]
        )
        == 1
    )
    assert "gone" in capsys.readouterr().err
    _tree(tmp_path, _skill("`make lint`\n"))
    assert (
        skill_refs.main(
            [
                "--root",
                str(tmp_path),
                "--files",
                ".agents/skills/x/SKILL.md",
                "Makefile",
            ]
        )
        == 0
    )


def test_a_path_in_backticks_inside_a_fence_is_checked(tmp_path: Path) -> None:
    files = {
        "tools/keep.py": "",
        **_skill("```markdown\n- Change: `tools/gone.py`\n```\n"),
    }
    assert any("tools/gone.py" in m for m in _check(tmp_path, files))


@pytest.mark.parametrize(
    "line",
    [
        "`make -j 4 gone`",
        "`make X=1 gone`",
        "`make -C build gone`",
        "`make adr-check gone`",
        "`make Gone`",
        "`make lint ARGS='validate x' gone`",
    ],
)
def test_make_options_and_extra_goals_are_read(tmp_path: Path, line: str) -> None:
    messages = _check(tmp_path, _skill(line + "\n"))
    assert any("gone" in m.lower() for m in messages), messages


def test_make_ignores_what_follows_a_shell_boundary(tmp_path: Path) -> None:
    text = "`make lint && gone-tool` `make test # then gone` `make lint > out.txt`\n"
    assert _check(tmp_path, _skill(text)) == []


def test_a_bare_word_line_is_not_a_make_target(tmp_path: Path) -> None:
    makefile = "FOO := bar\nexport BAZ\nifeq ($(X),1)\nelse\nendif\nreal: dep\n"
    targets = skill_refs.make_targets(makefile)
    assert targets == {"real"}


def test_indented_and_nested_fences_are_read(tmp_path: Path) -> None:
    text = "- item\n\n    ```sh\n    make gone\n    ```\n"
    assert any("gone" in m for m in _check(tmp_path, _skill(text)))
    nested = (
        "````md\nmake adr-check\n```sh\nmake gone2\n```\n````\nafter `make gone3`\n"
    )
    messages = _check(tmp_path / "nested", _skill(nested))
    assert {"gone2", "gone3"} <= {
        w for m in messages for w in m.replace("`", " ").split()
    }


def test_a_path_after_a_flag_or_dot_slash_is_checked(tmp_path: Path) -> None:
    files = {
        "tools/keep.py": "",
        **_skill("`--cfg=tools/gone/x.py` `./tools/gone/y.py` `./tools/keep.py`\n"),
    }
    messages = _check(tmp_path, files)
    assert len(messages) == 2


def test_a_repeated_stale_reference_is_reported_on_each_line(tmp_path: Path) -> None:
    messages = _check(tmp_path, _skill("`make gone`\n\n`make gone`\n"))
    assert [m.split(":")[1] for m in messages] == ["1", "3"]


def test_an_html_comment_line_is_not_a_make_command(tmp_path: Path) -> None:
    text = "```markdown\n<!-- generated by make lint from a.toml -->\n```\n"
    assert _check(tmp_path, _skill(text)) == []
