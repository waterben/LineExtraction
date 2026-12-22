"""The pure halves of the C++ tooling: what each one decides, without Git,
Bazel or a compiler."""

from __future__ import annotations

from pathlib import Path

import pytest

from tools.cpp import clang_tidy, compile_commands, coverage_check, sources


def test_sources_keeps_one_kind_and_drops_excluded_paths() -> None:
    candidates = [
        "native/a/src/a.cpp",
        "native/a/include/a/a.hpp",
        "native/a/BUILD.bazel",
        "tools/bazel/cc.bzl",
        "MODULE.bazel",
        "tests/golden/recorded.cpp",
        "python/pkg/module.py",
    ]
    exclusions = sources.read_exclusions("# a comment\n\ntests/golden/\n")
    assert sources.files("cpp", candidates, exclusions) == [
        "native/a/include/a/a.hpp",
        "native/a/src/a.cpp",
    ]
    assert sources.files("bazel", candidates, exclusions) == [
        "MODULE.bazel",
        "native/a/BUILD.bazel",
        "tools/bazel/cc.bzl",
    ]
    assert sources.files("bazel", candidates, exclusions, under="native") == [
        "native/a/BUILD.bazel"
    ]


def test_compile_commands_names_workspace_sources_and_skips_dependencies() -> None:
    aquery = {
        "actions": [
            {
                "mnemonic": "CppCompile",
                "arguments": [
                    "clang",
                    "-Inative/a/include",
                    "-c",
                    "native/a/src/a.cpp",
                    "-o",
                    "a.o",
                ],
            },
            {
                "mnemonic": "CppCompile",
                "arguments": ["clang", "-c", "external/googletest+/src/gtest.cc"],
            },
            {
                "mnemonic": "CppCompile",
                "arguments": ["clang", "-c", "third_party/lib/src/lib.cpp"],
            },
            {"mnemonic": "CppLink", "arguments": ["clang", "-o", "a"]},
        ]
    }
    entries = compile_commands.entries(aquery, "/exec", "/work/", ["native"])
    assert entries == [
        {
            "directory": "/exec",
            "arguments": [
                "clang",
                "-Inative/a/include",
                "-c",
                "/work/native/a/src/a.cpp",
                "-o",
                "a.o",
            ],
            "file": "/work/native/a/src/a.cpp",
        }
    ]


def test_a_vendored_include_directory_is_a_system_one() -> None:
    arguments = [
        "clang",
        "-Inative/a/include",
        "-Ibazel-out/k8-fastbuild/bin/native/a/include",
        "-Ivendored/lib/include",
        "-Ibazel-out/k8-fastbuild/bin/vendored/lib/include",
        "-Inative",
        "-I.",
        "-I/usr/include/lib",
        "-isystem",
        "external/lib",
    ]
    assert compile_commands.vendored_as_system(arguments, ["native"]) == [
        "clang",
        "-Inative/a/include",
        "-Ibazel-out/k8-fastbuild/bin/native/a/include",
        "-isystem",
        "vendored/lib/include",
        "-isystem",
        "bazel-out/k8-fastbuild/bin/vendored/lib/include",
        "-Inative",
        "-I.",
        "-I/usr/include/lib",
        "-isystem",
        "external/lib",
    ]


def test_clang_tidy_reports_a_source_no_action_compiles() -> None:
    expected = ["/w/native/a/src/a.cpp", "/w/native/a/src/orphan.cpp"]
    assert clang_tidy.unanalyzed(expected, ["/w/native/a/src/a.cpp"]) == [
        "/w/native/a/src/orphan.cpp"
    ]


LCOV = """\
SF:native/a/src/a.cpp
DA:1,1
DA:2,0
end_of_record
SF:native/a/src/a.cpp
DA:2,3
end_of_record
SF:native/a/test/a_test.cpp
DA:1,1
end_of_record
"""


def test_coverage_merges_records_and_measures_only_the_library() -> None:
    report = coverage_check.parse_lcov(LCOV)
    assert report["native/a/src/a.cpp"] == {1: 1, 2: 3}
    packages, problems = coverage_check.check(
        report,
        {"native/a": 100},
        ["native/a/src/a.cpp", "native/a/test/a_test.cpp", "native/a/cli/main.cpp"],
        ["native"],
    )
    assert packages == [coverage_check.Package("native/a", 2, 2)]
    assert problems == []


def test_coverage_finds_a_package_wherever_it_sits_under_a_root() -> None:
    roots = ["libs", "apps/tools"]
    assert coverage_check.package_of("libs/edge/src/edge.cpp", roots) == "libs/edge"
    assert (
        coverage_check.package_of("libs/geometry/core/include/core/core.hpp", roots)
        == "libs/geometry/core"
    )
    assert coverage_check.package_of("apps/tools/src/main.cpp", roots) == "apps/tools"
    assert coverage_check.package_of("libs/edge/test/edge_test.cpp", roots) is None
    assert coverage_check.package_of("native/a/src/a.cpp", roots) is None


def test_coverage_fails_below_the_floor_and_asks_to_raise_a_low_one() -> None:
    report = coverage_check.parse_lcov(
        "SF:native/a/src/a.cpp\nDA:1,1\nDA:2,0\nend_of_record\n"
    )
    _, below = coverage_check.check(
        report, {"native/a": 60}, ["native/a/src/a.cpp"], ["native"]
    )
    assert below == ["native/a covers 50.0% of its lines, below its floor of 60%"]
    _, above = coverage_check.check(
        report, {"native/a": 40}, ["native/a/src/a.cpp"], ["native"]
    )
    assert above == ["native/a covers 50.0%; raise its floor from 40 to 50"]


def test_coverage_fails_on_a_missing_floor_record_or_package() -> None:
    _, problems = coverage_check.check(
        {},
        {"native/gone": 100},
        ["native/a/src/a.cpp", "native/a/include/a/a.hpp"],
        ["native"],
    )
    assert problems == [
        "native/a/src/a.cpp is in no coverage record; do its tests still run?",
        f"native/a has no floor in {coverage_check.FLOORS}",
        f"{coverage_check.FLOORS} has a floor for native/gone, which has no sources",
    ]


def test_coverage_floors_ignore_comments() -> None:
    text = "# floors\nnative/a 90  # the example\n\n"
    assert coverage_check.parse_floors(text) == {"native/a": 90}


def test_the_database_build_writes_every_generated_header(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """A cached build leaves a generated header out of the execution root
    unless every output is downloaded, and clang reads it from there."""
    calls: list[tuple[str, ...]] = []

    def fake_bazel(*args: str) -> str:
        calls.append(args)
        return '{"actions": []}' if args[0] == "aquery" else "/somewhere\n"

    monkeypatch.setattr(compile_commands, "_bazel", fake_bazel)
    monkeypatch.setattr(compile_commands, "entries", lambda *_: [])
    compile_commands.generate(tmp_path / "compile_commands.json")
    [build] = [call for call in calls if call[0] == "build"]
    assert "--remote_download_outputs=all" in build
