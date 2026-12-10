"""tools/ci/changed.py: which paths each linter gets from `CHANGED_FILES`, that
they reach it as separate arguments, and which lists it refuses. The linters
are stubs on a scratch PATH that record the arguments they were called with."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from tools.ci import changed

ROOT = Path(__file__).resolve().parents[3]
LINTERS = ("ruff", "yamllint", "codespell", "buildifier", "shellcheck")
SPELL_FLAGS = ["--ignore-words=.codespellignore", "--ignore-regex=x"]
SKIP = "./tests/golden,./.git,*/node_modules,./uv.lock,./bazel-*"

# One line per call: the NUL-joined argv, then a newline.
STUB = """#!/bin/sh
printf '%s' "$(basename "$0")" >> "$STUB_LOG"
for arg in "$@"; do printf '\\0%s' "$arg" >> "$STUB_LOG"; done
printf '\\n' >> "$STUB_LOG"
exit "${STUB_EXIT:-0}"
"""


class Calls:
    def __init__(self, log: Path) -> None:
        self.log = log

    def all(self) -> list[list[str]]:
        if not self.log.exists():
            return []
        text = self.log.read_text(encoding="utf-8")
        return [line.split("\0") for line in text.splitlines()]


@pytest.fixture
def repo(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    """A scratch repository with stub linters first on PATH, as the cwd."""
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    for name in LINTERS:
        stub = bin_dir / name
        stub.write_text(STUB, encoding="utf-8")
        stub.chmod(0o755)
    work = tmp_path / "work"
    work.mkdir()
    monkeypatch.chdir(work)
    monkeypatch.setenv("PATH", f"{bin_dir}{os.pathsep}{os.environ['PATH']}")
    monkeypatch.setenv("STUB_LOG", str(tmp_path / "calls.log"))
    monkeypatch.delenv(changed.ENV, raising=False)
    return work


def calls() -> Calls:
    return Calls(Path(os.environ["STUB_LOG"]))


def touch(*paths: str) -> None:
    for path in paths:
        target = Path(path)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text("x\n", encoding="utf-8")


def listing(monkeypatch: pytest.MonkeyPatch, *entries: object) -> None:
    Path("list.json").write_text(json.dumps(list(entries)), encoding="utf-8")
    monkeypatch.setenv(changed.ENV, "list.json")


def main(*args: str) -> int:
    return changed.main(list(args))


def test_unset_means_the_whole_tree(
    repo: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    assert changed.load({}) is None
    assert changed.load({changed.ENV: ""}) is None
    assert changed.load({changed.ENV: "  "}) is None
    # A narrowed subcommand called without a list is a mistake, not a pass.
    assert main("run", "py") == 2
    assert "is not set" in capsys.readouterr().err
    assert calls().all() == []


def test_a_python_linter_gets_only_python_files(
    repo: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    touch("a.py", "pkg/b.pyi", "n.ipynb", "pyproject.toml", "notes.md", "c.yml")
    listing(monkeypatch, "a.py", "notes.md", "c.yml", "pkg/b.pyi", "n.ipynb")
    assert main("run", "py") == 0
    assert calls().all() == [
        [
            "ruff",
            "check",
            "--force-exclude",
            "--",
            "./a.py",
            "./pkg/b.pyi",
            "./n.ipynb",
        ]
    ]


def test_each_linter_owns_its_files(
    repo: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    touch("a.py", "c.yml", "d.yaml", ".yamllint", "README.md", "x/BUILD.bazel")
    listing(monkeypatch, "a.py", "c.yml", "d.yaml", ".yamllint", "README.md")
    assert main("run", "yaml") == 0
    assert calls().all() == [
        [
            "yamllint",
            "-c",
            ".yamllint.yml",
            "--",
            "./c.yml",
            "./d.yaml",
            "./.yamllint",
        ]
    ]


def test_a_deleted_path_is_dropped(
    repo: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    touch("kept.py")
    listing(monkeypatch, "gone.py", "kept.py")
    assert main("run", "py") == 0
    assert calls().all() == [["ruff", "check", "--force-exclude", "--", "./kept.py"]]
    # Only deleted files: the linter is not called at all.
    listing(monkeypatch, "gone.py")
    assert main("run", "py") == 0
    assert len(calls().all()) == 1
    assert "nothing to lint" in capsys.readouterr().out


def test_nothing_owned_runs_nothing_and_passes(
    repo: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    touch("README.md")
    listing(monkeypatch, "README.md")
    for linter in ("py", "yaml", "shell"):
        assert main("run", linter, "--", "tools/a.sh") == 0
    listing(monkeypatch)
    assert main("run", "spell", "--skip", SKIP, "--", *SPELL_FLAGS) == 0
    assert calls().all() == []


def test_spell_skip_still_applies(repo: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    names = [
        "uv.lock",
        "tests/golden/g.txt",
        "web/node_modules/p/x.md",
        "bazel-out/f.txt",
        "docs/a.md",
        ".git/config",
        ".agents/skills/x/SKILL.md",
        "docs/.hidden.md",
        "docs/.cache/b.md",
    ]
    touch(*names, "uv.lock.md")
    listing(monkeypatch, *names, "uv.lock.md")
    assert main("run", "spell", "--skip", SKIP, "--", *SPELL_FLAGS) == 0
    assert calls().all() == [
        ["codespell", *SPELL_FLAGS, "--", "./docs/a.md", "./uv.lock.md"]
    ]


@pytest.mark.parametrize("flag", ["--check-hidden", "-H", "-qH"])
def test_spell_reads_hidden_paths_when_codespell_is_told_to(
    repo: Path, monkeypatch: pytest.MonkeyPatch, flag: str
) -> None:
    names = [".agents/skills/x/SKILL.md", "docs/.hidden.md", "docs/a.md"]
    touch(*names)
    listing(monkeypatch, *names)
    flags = [*SPELL_FLAGS, flag]
    assert main("run", "spell", "--skip", SKIP, "--", *flags) == 0
    assert calls().all() == [["codespell", *flags, "--", *[f"./{n}" for n in names]]]


def test_paths_reach_a_linter_as_separate_arguments(
    repo: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    hostile = ["-rf.py", "a b.py", "$(touch pwned).py", "x;y.py", "q'uote.py", "é.py"]
    touch(*hostile)
    listing(monkeypatch, *hostile)
    assert main("run", "py") == 0
    assert calls().all() == [
        ["ruff", "check", "--force-exclude", "--", *[f"./{name}" for name in hostile]]
    ]
    assert not Path("pwned").exists()


@pytest.mark.parametrize(
    "entry, message",
    [
        (7, "not a string"),
        (None, "not a string"),
        ("", "empty path"),
        ("/etc/passwd", "not a relative path"),
        ("a/../../b.py", "'..' segment"),
        ("..", "'..' segment"),
        ("a\nb.py", "control character"),
        ("a\x1bb.py", "control character"),
        ("a\x85b.py", "control character"),
        ("a b.py", "control character"),
        ("a�b.py", "control character"),
        ("a\\b.py", "not a relative path"),
    ],
)
def test_an_untrustworthy_entry_fails_the_run(
    repo: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    entry: object,
    message: str,
) -> None:
    touch("ok.py")
    listing(monkeypatch, "ok.py", entry)
    assert main("run", "py") == 2
    assert message in capsys.readouterr().err
    assert calls().all() == []


@pytest.mark.parametrize("text", ["", "not json", '{"a": 1}', '"a.py"', b"\xff\xfe"])
def test_a_value_that_is_not_a_json_list_fails_the_run(
    repo: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    text: str | bytes,
) -> None:
    data = text if isinstance(text, bytes) else text.encode()
    Path("list.json").write_bytes(data)
    monkeypatch.setenv(changed.ENV, "list.json")
    assert main("run", "py") == 2
    assert "changed:" in capsys.readouterr().err
    assert calls().all() == []


def test_a_missing_list_file_fails_the_run(
    repo: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv(changed.ENV, "absent.json")
    assert main("run", "py") == 2


def test_a_linter_failure_is_the_runs_failure(
    repo: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    touch("a.py")
    listing(monkeypatch, "a.py")
    monkeypatch.setenv("STUB_EXIT", "3")
    assert main("run", "py") == 3


def write_scripts() -> list[str]:
    touch("tools/a.sh", "tools/b.sh", "docs/x.md", "containers/toolchain.env")
    Path("tools/a.sh").write_text("#!/bin/bash\necho a\n", encoding="utf-8")
    Path("tools/b.sh").write_text(
        "#!/bin/bash\n"
        "# shellcheck source=containers/toolchain.env\n"
        'source "$root/containers/toolchain.env"\n'
        "# shellcheck source=/dev/null\n"
        ". /usr/share/other.sh\n",
        encoding="utf-8",
    )
    return ["tools/a.sh", "tools/b.sh"]


def test_only_listed_scripts_are_linted(
    repo: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    scripts = write_scripts()
    listing(monkeypatch, "tools/a.sh", "docs/x.md")
    assert main("run", "shell", "--", *scripts) == 0
    assert calls().all() == [["shellcheck", "-x", "--", "./tools/a.sh"]]


@pytest.mark.parametrize("sourced", ["containers/toolchain.env", "tools/other.sh"])
def test_a_sourced_shell_file_widens_lint_shell(
    repo: Path, monkeypatch: pytest.MonkeyPatch, sourced: str
) -> None:
    scripts = write_scripts()
    if sourced == "tools/other.sh":
        Path("tools/b.sh").write_text(
            '#!/bin/bash\n. "$d/other.sh"\n', encoding="utf-8"
        )
    touch(sourced)
    listing(monkeypatch, sourced)
    assert main("run", "shell", "--", *scripts) == 0
    assert calls().all() == [["shellcheck", "-x", "--", *[f"./{s}" for s in scripts]]]


def test_a_deleted_sourced_file_widens_lint_shell(
    repo: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    scripts = write_scripts()
    listing(monkeypatch, "containers/gone-but-named/toolchain.env")
    assert main("run", "shell", "--", *scripts) == 0
    assert calls().all() == [["shellcheck", "-x", "--", *[f"./{s}" for s in scripts]]]


def test_a_script_naming_a_listed_file_anywhere_widens_lint_shell(
    repo: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    scripts = write_scripts()
    Path("tools/b.sh").write_text(
        '#!/bin/bash\n[ -f x ] && . "$d/other.sh"\n', encoding="utf-8"
    )
    touch("tools/other.sh")
    listing(monkeypatch, "tools/other.sh")
    assert main("run", "shell", "--", *scripts) == 0
    assert calls().all() == [["shellcheck", "-x", "--", *[f"./{s}" for s in scripts]]]


def test_a_script_naming_only_itself_does_not_widen(
    repo: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    scripts = write_scripts()
    Path("tools/a.sh").write_text("#!/bin/bash\necho usage: a.sh\n", encoding="utf-8")
    listing(monkeypatch, "tools/a.sh")
    assert main("run", "shell", "--", *scripts) == 0
    assert calls().all() == [["shellcheck", "-x", "--", "./tools/a.sh"]]


def test_dev_null_directives_do_not_widen(
    repo: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    scripts = write_scripts()
    touch("null", "docs/y.md")
    listing(monkeypatch, "null", "docs/y.md")
    assert main("run", "shell", "--", *scripts) == 0
    assert calls().all() == []


@pytest.mark.parametrize("linter", ["py", "yaml", "spell", "shell"])
def test_a_path_starting_with_a_dash_never_reaches_a_linter_bare(
    repo: Path, monkeypatch: pytest.MonkeyPatch, linter: str
) -> None:
    suffix = {"py": ".py", "yaml": ".yml", "spell": ".md", "shell": ".sh"}[linter]
    names = [f"-x{suffix}", f"d/-y{suffix}"]
    if linter == "spell":
        names.append("-")
    touch(*names)
    listing(monkeypatch, *names)
    shell_scripts = [n for n in names if n.endswith(".sh")]
    extra = shell_scripts if linter == "shell" else []
    if linter == "spell":
        extra = SPELL_FLAGS
    assert main("run", linter, "--", *extra) == 0
    (call,) = calls().all()
    sent = call[call.index("--") + 1 :]
    assert sent
    assert all(path.startswith("./") for path in sent)
    assert len(sent) == len(names)


def test_cpp_gets_only_the_bazel_files_the_formatters_read(
    repo: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    if not (ROOT / "tools/cpp/sources.py").exists():
        pytest.skip("this repository has no C++ module")
    # The scratch repository is the cwd: a Git tree with one tracked file per kind.
    subprocess.run(["git", "init", "-q"], check=True)
    touch(
        "native/BUILD.bazel",
        "native/rules.bzl",
        "native/a.cc",
        "tests/fixtures/BUILD",
        "MODULE.bazel",
    )
    subprocess.run(["git", "add", "-A"], check=True)
    shutil.copytree(
        ROOT / "tools" / "cpp", "tools/cpp", ignore=shutil.ignore_patterns("tests")
    )
    Path("tools/__init__.py").write_text("", encoding="utf-8")
    Path("tools/quality").mkdir()
    shutil.copy(ROOT / "tools/quality/format-exclusions.txt", "tools/quality/")
    listing(
        monkeypatch,
        "native/BUILD.bazel",
        "native/rules.bzl",
        "native/a.cc",
        "tests/fixtures/BUILD",
        "gone/BUILD",
    )
    monkeypatch.setenv("PYTHONPATH", os.getcwd())
    monkeypatch.syspath_prepend(os.getcwd())
    assert main("run", "cpp") == 0
    assert calls().all() == [
        [
            "buildifier",
            "-mode=check",
            "-lint=warn",
            "--",
            "./native/BUILD.bazel",
            "./native/rules.bzl",
        ]
    ]


def test_the_module_runs_as_a_command(
    repo: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    touch("a.py")
    listing(monkeypatch, "a.py")
    done = subprocess.run(
        [sys.executable, "-m", "tools.ci.changed", "run", "py"],
        env={**os.environ, "PYTHONPATH": str(ROOT)},
        capture_output=True,
        text=True,
        check=False,
    )
    assert done.returncode == 0, done.stderr
    assert calls().all() == [["ruff", "check", "--force-exclude", "--", "./a.py"]]
