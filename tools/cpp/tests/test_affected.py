"""tools/cpp/affected.py: which Bazel patterns a changed-file list runs, against
a stub `bazel` that answers `cquery` from a fixture graph."""

from __future__ import annotations

import json
import re
import stat
import sys
from pathlib import Path

import pytest

from tools.cpp import affected

# Answers `bazel cquery [flags] --output=label_kind
# 'rdeps(//..., set("<path>" ...)) except attr(tags, "\\bmanual\\b", //...)'`
# from the JSON graph in $STUB_GRAPH, which maps a path to the label_kind lines
# its reverse dependencies print; a path it does not list is not a target, and
# Bazel exits 7 for it. Lines the graph's "manual" list names are dropped, as
# the `except` clause drops them, and every line gets the configuration suffix
# cquery appends. Every call is logged to $STUB_LOG.
STUB = """#!PYTHON
import json, os, re, sys

with open(os.environ["STUB_LOG"], "a", encoding="utf-8") as log:
    log.write(" ".join(sys.argv[1:]) + "\\n")
graph = json.load(open(os.environ["STUB_GRAPH"], encoding="utf-8"))
manual = graph.pop("manual")
match = re.fullmatch(
    r'rdeps\\(//\\.\\.\\., set\\(((?:"[^"]+" ?)+)\\)\\)'
    r' except attr\\(tags, "\\\\bmanual\\\\b", //\\.\\.\\.\\)',
    sys.argv[-1],
)
if sys.argv[1] != "cquery" or match is None:
    print("ERROR: unexpected command", file=sys.stderr)
    sys.exit(7)
paths = re.findall(r'"([^"]+)"', match[1])
if any(path not in graph for path in paths):
    print("Loading: 0 packages loaded", file=sys.stderr)
    print("ERROR: no such target", file=sys.stderr)
    sys.exit(7)
lines = dict.fromkeys(line for path in paths for line in graph[path])
for line in lines:
    if line.split()[-1] not in manual:
        print(line + (" (null)" if line.startswith("source") else " (3b98930)"))
""".replace("#!PYTHON", f"#!{sys.executable}")

# Two packages: `core` and `app`, which depends on it. `core`'s source is
# reached by both tests; `app`'s by its own. `core/notes.txt` exists in the
# package but no rule names it. `app/slow.cpp` is also reached by a manual
# test.
GRAPH = {
    "native/core/src/core.cpp": [
        "cc_library rule //native/core:core",
        "cc_library rule //native/app:app",
        "cc_test rule //native/core:core_test",
        "cc_test rule //native/app:app_test",
        "source file //native/core:src/core.cpp",
    ],
    "native/app/src/app.cpp": [
        "cc_library rule //native/app:app",
        "cc_test rule //native/app:app_test",
        "source file //native/app:src/app.cpp",
    ],
    "native/app/slow.cpp": [
        "cc_library rule //native/app:app",
        "cc_test rule //native/app:app_test",
        "cc_test rule //native/app:slow_test",
        "source file //native/app:slow.cpp",
    ],
    "native/core/notes.txt": ["source file //native/core:notes.txt"],
    "native/app/README.txt": ["source file //native/app:README.txt"],
    "manual": ["//native/app:slow_test"],
}
ROOTS = ["native"]


class Stub:
    def __init__(self, root: Path) -> None:
        self.root = root
        self.log = root / "log"
        self.log.write_text("", encoding="utf-8")
        graph = root / "graph.json"
        graph.write_text(json.dumps(GRAPH), encoding="utf-8")
        self.command = root / "bazel"
        self.command.write_text(STUB, encoding="utf-8")
        self.command.chmod(self.command.stat().st_mode | stat.S_IEXEC)
        self.environment = {"STUB_LOG": str(self.log), "STUB_GRAPH": str(graph)}
        # The repository the changed paths are looked up in: a vendored
        # library outside the C++ roots under its own BUILD.bazel.
        self.workdir = root / "repo"
        (self.workdir / "third_party/lib").mkdir(parents=True)
        (self.workdir / "third_party/lib/BUILD.bazel").write_text("", encoding="utf-8")

    def run(
        self, monkeypatch: pytest.MonkeyPatch, listed: list[str], flags: list[str]
    ) -> list[str]:
        for name, value in self.environment.items():
            monkeypatch.setenv(name, value)
        return affected.patterns(
            listed, ROOTS, [str(self.command)], flags, self.workdir
        )

    def calls(self) -> list[str]:
        return self.log.read_text(encoding="utf-8").splitlines()


@pytest.fixture
def stub(tmp_path: Path) -> Stub:
    return Stub(tmp_path)


def test_a_source_change_tests_its_package_and_dependents(
    stub: Stub, monkeypatch: pytest.MonkeyPatch
) -> None:
    found = stub.run(monkeypatch, ["native/core/src/core.cpp"], ["--config=x"])
    assert found == ["//native/app:app_test", "//native/core:core_test"]
    assert all("--config=x" in call for call in stub.calls())
    # A package nothing else depends on tests only itself.
    assert stub.run(monkeypatch, ["native/app/src/app.cpp"], []) == [
        "//native/app:app_test"
    ]


def test_every_changed_file_is_asked_in_one_combined_query(
    stub: Stub, monkeypatch: pytest.MonkeyPatch
) -> None:
    listed = ["native/core/src/core.cpp", "docs/a.md", "native/app/src/app.cpp"]
    assert stub.run(monkeypatch, listed, []) == [
        "//native/app:app_test",
        "//native/core:core_test",
    ]
    (call,) = stub.calls()
    assert call.startswith("cquery ")
    assert '"native/core/src/core.cpp"' in call and '"native/app/src/app.cpp"' in call


def test_a_manual_test_is_left_out_of_the_named_set(
    stub: Stub, monkeypatch: pytest.MonkeyPatch
) -> None:
    # `//...` skips a test tagged manual; naming it would run it.
    assert stub.run(monkeypatch, ["native/app/slow.cpp"], []) == [
        "//native/app:app_test"
    ]
    (call,) = stub.calls()
    assert call.endswith(r' except attr(tags, "\bmanual\b", //...)')


@pytest.mark.parametrize(
    "path",
    [
        "native/core/BUILD.bazel",
        "BUILD",
        "tools/bazel/cc.bzl",
        "defs/rules.bzl",
        "MODULE.bazel",
        "MODULE.bazel.lock",
        ".bazelrc",
        ".bazelversion",
        ".bazelignore",
        "WORKSPACE.bzlmod",
        "REPO.bazel",
    ],
)
def test_a_bazel_file_widens_to_everything(
    stub: Stub,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    path: str,
) -> None:
    assert stub.run(monkeypatch, ["docs/a.md", path], []) == ["//..."]
    assert capsys.readouterr().err.startswith(f"affected: widening to //...: {path}: ")


@pytest.mark.parametrize(
    "path",
    [
        "native/core/gone.cpp",  # deleted: Bazel knows no such target
        "native/core/odd name.cpp",  # not a name that is safe to put in a query
        'native/core/"x".cpp',
    ],
)
def test_an_unowned_file_widens_to_everything(
    stub: Stub, monkeypatch: pytest.MonkeyPatch, path: str
) -> None:
    assert stub.run(monkeypatch, ["native/core/src/core.cpp", path], []) == ["//..."]


def test_a_file_no_rule_names_widens_to_everything(
    stub: Stub, monkeypatch: pytest.MonkeyPatch
) -> None:
    # A target Bazel knows (an exports_files source, say) that nothing reaches.
    assert stub.run(monkeypatch, ["native/core/notes.txt"], []) == ["//..."]


def test_targets_no_rule_reaches_widen_when_they_are_all_there_is(
    stub: Stub, monkeypatch: pytest.MonkeyPatch
) -> None:
    # Several targets Bazel knows, and no rule depends on any of them: nothing
    # says which tests they could affect, so the whole tree runs.
    listed = ["native/core/notes.txt", "native/app/README.txt"]
    assert stub.run(monkeypatch, listed, []) == ["//..."]


def test_a_target_no_rule_reaches_does_not_widen_beside_an_owned_file(
    stub: Stub, monkeypatch: pytest.MonkeyPatch
) -> None:
    # Among several files, a target Bazel knows that no rule depends on cannot
    # affect a test, so the owned file's tests run alone. A file Bazel does not
    # know as a target at all fails the combined query and widens instead.
    found = stub.run(
        monkeypatch, ["native/core/src/core.cpp", "native/core/notes.txt"], []
    )
    assert found == ["//native/app:app_test", "//native/core:core_test"]


@pytest.mark.parametrize(
    "path",
    [
        "third_party/lib/src/x.c",
        "third_party/lib/deleted/dir/x.c",  # the directory is gone too
        "third_party/lib/README.md",
    ],
)
def test_a_file_in_a_bazel_package_outside_the_roots_widens(
    stub: Stub,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    path: str,
) -> None:
    assert stub.run(monkeypatch, [path], []) == ["//..."]
    assert stub.calls() == []
    assert capsys.readouterr().err.startswith(f"affected: widening to //...: {path}: ")


def test_a_file_outside_every_package_and_root_is_ignored(
    stub: Stub, monkeypatch: pytest.MonkeyPatch
) -> None:
    (stub.workdir / "bazel-bin").mkdir()
    (stub.workdir / "bazel-bin/BUILD").write_text("", encoding="utf-8")
    listed = ["docs/a.md", "third_party/other/x.c", "bazel-bin/out.txt"]
    assert stub.run(monkeypatch, listed, []) == []
    assert stub.calls() == []


def test_a_failed_query_widens_and_says_why(
    stub: Stub,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    assert stub.run(monkeypatch, ["native/core/gone.cpp"], []) == ["//..."]
    assert capsys.readouterr().err == (
        "affected: widening to //...: the query: ERROR: no such target\n"
    )


def test_a_missing_bazel_widens_and_says_why(
    stub: Stub, capsys: pytest.CaptureFixture[str]
) -> None:
    found = affected.patterns(
        ["native/core/src/core.cpp"],
        ROOTS,
        [str(stub.root / "absent")],
        [],
        stub.workdir,
    )
    assert found == ["//..."]
    assert "affected: widening to //...: the query: " in capsys.readouterr().err


def test_no_cpp_change_runs_nothing(
    stub: Stub, monkeypatch: pytest.MonkeyPatch
) -> None:
    listed = ["docs/a.md", "tools/ci/scope.py", "nativeish/x.cpp"]
    assert stub.run(monkeypatch, listed, []) == []
    assert stub.calls() == []


def test_a_source_no_test_reaches_runs_nothing(
    stub: Stub, monkeypatch: pytest.MonkeyPatch
) -> None:
    graph = json.loads(Path(stub.environment["STUB_GRAPH"]).read_text("utf-8"))
    graph["native/app/cli.cpp"] = ["cc_binary rule //native/app:cli"]
    Path(stub.environment["STUB_GRAPH"]).write_text(json.dumps(graph), "utf-8")
    assert stub.run(monkeypatch, ["native/app/cli.cpp"], []) == []


def test_unset_runs_everything(
    stub: Stub, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.delenv("CHANGED_FILES", raising=False)
    assert affected.main(["--bazel", str(stub.command)]) == 0
    assert capsys.readouterr().out == "//...\n"
    monkeypatch.setenv("CHANGED_FILES", "  ")
    assert affected.main(["--bazel", str(stub.command)]) == 0
    assert capsys.readouterr().out == "//...\n"
    assert stub.calls() == []


def test_the_command_prints_one_pattern_per_line_and_refuses_a_bad_list(
    stub: Stub,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    tmp_path: Path,
) -> None:
    for name, value in stub.environment.items():
        monkeypatch.setenv(name, value)
    (stub.workdir / "tools/cpp").mkdir(parents=True)
    (stub.workdir / "tools/cpp/roots.txt").write_text("native\n", encoding="utf-8")
    monkeypatch.chdir(stub.workdir)
    listed = tmp_path / "changed.json"
    listed.write_text(json.dumps(["native/core/src/core.cpp"]), encoding="utf-8")
    monkeypatch.setenv("CHANGED_FILES", str(listed))
    assert affected.main(["--bazel", str(stub.command)]) == 0
    assert capsys.readouterr().out == "//native/app:app_test\n//native/core:core_test\n"
    listed.write_text(json.dumps(["../x"]), encoding="utf-8")
    assert affected.main(["--bazel", str(stub.command)]) == 2
    assert capsys.readouterr().out == ""


def test_the_ci_guide_names_exactly_the_bazel_files_that_widen() -> None:
    # The guide names, in prose, the Bazel files that run //...; held to the
    # code both ways: a name the guide adds that the code does not widen on
    # fails, as does one the code adds that the guide omits.
    root = Path(__file__).resolve().parents[3]
    guide = (root / "docs" / "development" / "ci.md").read_text(encoding="utf-8")
    prose = " ".join(guide.split())
    bullet = prose.split("a changed file is a Bazel file:", 1)[1].split(";", 1)[0]
    named = set(re.findall(r"`([^`]+)`", bullet))
    lock = "MODULE.bazel.lock"
    assert lock in affected.BAZEL_NAMES and "its lock" in bullet
    patterns = {".bzl", "WORKSPACE*", affected.BAZEL_DIRECTORY}
    assert named == (affected.BAZEL_NAMES - {lock}) | patterns
    # The two patterns the bullet names, held to the code by behavior.
    assert affected.is_bazel_file("native/pkg/defs.bzl")
    assert affected.is_bazel_file("WORKSPACE.bzlmod")
    assert affected.is_bazel_file(f"{affected.BAZEL_DIRECTORY}cc.bzl")
