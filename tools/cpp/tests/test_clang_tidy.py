"""tools/cpp/clang_tidy.py's changed-files mode: which translation units a list
of changed files reaches, read from the dependency files a compile wrote."""

from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path
from typing import Any

import pytest

from tools.ci import changed
from tools.cpp import clang_tidy, compile_commands, roots, sources

ROOTS = ["native"]
UNITS = [
    "native/a/src/a.cpp",
    "native/a/test/a_test.cpp",
    "native/b/src/b.cpp",
]
READS = {
    "native/a/src/a.cpp": {"native/a/src/a.cpp", "native/a/include/a/a.hpp"},
    "native/a/test/a_test.cpp": {
        "native/a/test/a_test.cpp",
        "native/a/include/a/a.hpp",
    },
    "native/b/src/b.cpp": {
        "native/b/src/b.cpp",
        "native/b/include/b/b.hpp",
        "native/a/include/a/a.hpp",
        "third_party/x/x.h",
    },
}


def select(
    listed: list[str], reads: dict[str, set[str] | None] | None = None
) -> clang_tidy.Selection:
    known = READS if reads is None else reads
    return clang_tidy.select(listed, UNITS, lambda unit: known.get(unit), ROOTS)


@pytest.mark.parametrize(
    "path",
    [
        ".clang-tidy",
        "native/a/.clang-tidy",
        ".bazelrc",
        "MODULE.bazel",
        "MODULE.bazel.lock",
        "tools/cpp/clang_tidy.py",
        "tools/bazel/cc.bzl",
        "other/defs.bzl",
        "containers/packages/ubuntu-cpp.txt",
        "Makefile",
    ],
)
def test_a_global_input_analyzes_every_unit(path: str) -> None:
    selection = select(["native/a/src/a.cpp", path])
    assert selection.everything
    assert selection.reason.startswith(path)


def test_a_changed_source_is_analyzed_alone() -> None:
    selection = select(["native/b/src/b.cpp", "docs/readme.md"])
    assert not selection.everything
    assert selection.units == ("native/b/src/b.cpp",)
    assert selection.sources == ("native/b/src/b.cpp",)


def test_a_changed_header_analyzes_every_unit_including_it() -> None:
    assert select(["native/a/include/a/a.hpp"]).units == tuple(UNITS)
    assert select(["native/b/include/b/b.hpp"]).units == ("native/b/src/b.cpp",)


def test_a_header_outside_the_roots_is_mapped_too() -> None:
    assert select(["third_party/x/x.h"]).units == ("native/b/src/b.cpp",)


def test_a_header_nothing_includes_analyzes_nothing() -> None:
    selection = select(["native/a/include/a/unused.hpp"])
    assert not selection.everything
    assert selection.units == ()


def test_a_package_file_reaches_its_units_and_their_dependents() -> None:
    assert select(["native/a/BUILD.bazel"]).units == tuple(UNITS)
    assert select(["native/b/BUILD.bazel"]).units == ("native/b/src/b.cpp",)


def test_an_unknown_dependency_file_widens_a_header_change() -> None:
    reads: dict[str, set[str] | None] = {**READS, "native/b/src/b.cpp": None}
    selection = select(["native/a/include/a/a.hpp"], reads)
    assert selection.everything
    assert "native/b/src/b.cpp" in selection.reason


def test_an_unknown_dependency_file_does_not_widen_a_source_or_a_document() -> None:
    reads: dict[str, set[str] | None] = dict.fromkeys(UNITS)
    selection = select(["native/a/src/a.cpp", "docs/guide.md"], reads)
    assert not selection.everything
    assert selection.units == ("native/a/src/a.cpp",)


def test_a_deleted_source_is_dropped_but_still_reported_as_changed() -> None:
    selection = select(["native/a/src/gone.cpp"])
    assert selection.units == ()
    assert selection.sources == ("native/a/src/gone.cpp",)


def test_only_paths_that_can_reach_a_unit_need_the_database() -> None:
    assert not clang_tidy.reaches_a_unit("docs/ci.md", ROOTS)
    assert not clang_tidy.reaches_a_unit("python/pkg/x.py", ROOTS)
    assert clang_tidy.reaches_a_unit("native/a/data.txt", ROOTS)
    assert clang_tidy.reaches_a_unit("third_party/x/x.h", ROOTS)
    assert clang_tidy.reaches_a_unit("third_party/x/BUILD.bazel", ROOTS)
    assert clang_tidy.reaches_a_unit(".clang-tidy", ROOTS)


def test_a_dependency_file_is_parsed_like_make_reads_it() -> None:
    text = "out/a.o: native/a/src/a.cpp \\\n  native/a/include/a/a.hpp \\\n  dir/with\\ space.h\n"
    assert clang_tidy.parse_dependency_file(text) == [
        "native/a/src/a.cpp",
        "native/a/include/a/a.hpp",
        "dir/with space.h",
    ]
    assert clang_tidy.parse_dependency_file("") == []


def test_the_dependency_file_is_the_word_after_mf() -> None:
    assert clang_tidy.dependency_file({"arguments": ["cc", "-MD", "-MF", "o/a.d"]}) == (
        "o/a.d"
    )
    assert clang_tidy.dependency_file({"arguments": ["cc", "-MFo/a.d"]}) == "o/a.d"
    assert clang_tidy.dependency_file({"command": "cc -MF 'o/a b.d' -c a.cpp"}) == (
        "o/a b.d"
    )
    assert clang_tidy.dependency_file({"arguments": ["cc", "-c", "a.cpp"]}) is None


def test_dependencies_resolve_bazel_links_to_workspace_paths(tmp_path: Path) -> None:
    workspace = tmp_path / "workspace"
    header = workspace / "native/a/include/a/a.hpp"
    header.parent.mkdir(parents=True)
    header.write_text("", encoding="utf-8")
    execroot = tmp_path / "execroot"
    virtual = execroot / "bazel-out/bin/native/a/_virtual_includes/a/a"
    virtual.mkdir(parents=True)
    (virtual / "a.hpp").symlink_to(header)
    (execroot / "native").symlink_to(workspace / "native")
    (execroot / "a.d").write_text(
        "a.o: native/a/src/a.cpp bazel-out/bin/native/a/_virtual_includes/a/a/a.hpp"
        " /usr/include/stdio.h\n",
        encoding="utf-8",
    )
    entry = {"directory": str(execroot), "arguments": ["cc", "-MF", "a.d"]}
    found = clang_tidy.read_dependencies(entry, str(workspace))
    assert found is not None
    assert "native/a/include/a/a.hpp" in found
    assert "native/a/src/a.cpp" in found
    assert not any(path.startswith("/usr") for path in found)
    missing = {"directory": str(execroot), "arguments": ["cc", "-MF", "gone.d"]}
    assert clang_tidy.read_dependencies(missing, str(workspace)) is None


def test_files_are_held_to_the_changed_list_rules() -> None:
    assert clang_tidy._listed(["./native/a.cpp", "native/a.cpp"]) == ["native/a.cpp"]
    with pytest.raises(changed.ChangedError):
        clang_tidy._listed(["../outside.cpp"])


def _compile_database(workspace: Path, scratch: Path) -> list[dict[str, Any]]:
    """A database like Bazel's, for two units, each with a dependency file
    the real compiler wrote."""
    (workspace / "native/a/include/a").mkdir(parents=True)
    (workspace / "native/a/src").mkdir(parents=True)
    (workspace / "native/a/include/a/a.hpp").write_text(
        "#pragma once\nint answer();\n", encoding="utf-8"
    )
    (workspace / "native/a/src/a.cpp").write_text(
        '#include "a/a.hpp"\nint answer() { return 42; }\n', encoding="utf-8"
    )
    (workspace / "native/a/src/b.cpp").write_text(
        "int other() { return 1; }\n", encoding="utf-8"
    )
    entries = []
    for name in ("a", "b"):
        source = workspace / f"native/a/src/{name}.cpp"
        arguments = [
            "clang++",
            "-std=c++20",
            "-Inative/a/include",
            "-MD",
            "-MF",
            str(scratch / f"{name}.d"),
            "-c",
            str(source),
            "-o",
            str(scratch / f"{name}.o"),
        ]
        subprocess.run(arguments, cwd=workspace, check=True)
        entries.append(
            {"directory": str(workspace), "arguments": arguments, "file": str(source)}
        )
    return entries


@pytest.mark.skipif(
    not (shutil.which("clang++") and shutil.which("clang-tidy")),
    reason="needs clang++ and clang-tidy",
)
def test_a_header_change_reaches_the_unit_the_compiler_saw_include_it(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    workspace = tmp_path / "workspace"
    scratch = tmp_path / "out"
    scratch.mkdir()
    workspace.mkdir()
    entries = _compile_database(workspace, scratch)
    (workspace / ".clang-tidy").write_text(
        "Checks: '-*,misc-definitions-in-headers'\n", encoding="utf-8"
    )
    monkeypatch.chdir(workspace)
    monkeypatch.setattr(roots, "read", lambda: ["native"])
    monkeypatch.setattr(sources, "exclusions", lambda: [])
    monkeypatch.setattr(
        sources,
        "candidates",
        lambda: ["native/a/src/a.cpp", "native/a/src/b.cpp"],
    )

    def generate(output: Path, flags: object = ()) -> list[dict[str, Any]]:
        output.write_text(json.dumps(entries), encoding="utf-8")
        return entries

    monkeypatch.setattr(compile_commands, "generate", generate)
    listing = tmp_path / "changed.json"
    listing.write_text(json.dumps(["native/a/include/a/a.hpp"]), encoding="utf-8")
    monkeypatch.setenv("CHANGED_FILES", str(listing))
    assert clang_tidy.main([]) == 0
    out = capsys.readouterr()
    assert "reach 1 of 2 translation unit(s)" in out.err
    assert "clang_tidy: 1 file(s), 0 with findings" in out.out

    assert clang_tidy.main(["--files", "docs/readme.md"]) == 0
    assert "no changed file reaches" in capsys.readouterr().out

    assert clang_tidy.main(["--files", ".clang-tidy"]) == 0
    out = capsys.readouterr()
    assert "analyzing every unit" in out.err
    assert "clang_tidy: 2 file(s), 0 with findings" in out.out
