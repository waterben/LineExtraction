"""The determinism check: what it reports in a synthetic tree, and that the
command line reads a tree it is given and exits non-zero on a finding."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

from tools.quality import determinism

ROOT = Path(__file__).resolve().parents[3]


def lines_of(findings: list[determinism.Finding]) -> list[str]:
    return [f"{finding.path}:{finding.line}" for finding in findings]


def test_relative_import_depth() -> None:
    top = determinism.relative_imports("python/pkg/mod.py", "from .. import x\n")
    assert lines_of(top) == ["python/pkg/mod.py:1"]

    deep = "python/pkg/a/b/mod.py"
    assert determinism.relative_imports(deep, "from ... import x\n") == []
    beside = determinism.relative_imports(
        "python/pkg/a/b/other.py", "\nfrom .... import x\n"
    )
    assert lines_of(beside) == ["python/pkg/a/b/other.py:2"]


def test_relative_import_inside_the_package_is_accepted() -> None:
    text = "from . import a\nfrom .b import c\nfrom .. import d\n"
    assert determinism.relative_imports("python/pkg/sub/mod.py", text) == []
    assert (
        determinism.relative_imports("python/pkg/__init__.py", "from . import a\n")
        == []
    )


def test_relative_import_climbing_with_a_module_name_is_reported() -> None:
    text = "from ..sibling import thing\n"
    assert lines_of(determinism.relative_imports("python/pkg/mod.py", text)) == [
        "python/pkg/mod.py:1"
    ]


def test_relative_import_is_found_wherever_it_sits() -> None:
    text = "def f() -> None:\n    from .. import x\n\nfrom ..y import (\n    z,\n)\n"
    found = determinism.relative_imports("python/pkg/mod.py", text)
    assert lines_of(found) == ["python/pkg/mod.py:2", "python/pkg/mod.py:4"]


def test_only_python_under_a_package_is_scanned() -> None:
    text = "from ... import x\n"
    assert determinism.relative_imports("tools/ci/scope.py", text) == []
    assert determinism.relative_imports("python/lone.py", text) == []
    assert determinism.relative_imports("python/pkg/notes.txt", text) == []


def test_unparsable_python_is_reported_rather_than_skipped() -> None:
    found = determinism.relative_imports("python/pkg/mod.py", "def (:\n")
    assert lines_of(found) == ["python/pkg/mod.py:1"]
    version = f"Python {sys.version_info.major}.{sys.version_info.minor}"
    assert f"cannot be parsed with {version}" in found[0].message


def test_command_line_reads_the_tree_it_is_given(tmp_path: Path) -> None:
    package = tmp_path / "python" / "pkg"
    package.mkdir(parents=True)
    (package / "mod.py").write_text("from .. import x\n", encoding="utf-8")
    (package / "fine.py").write_text("from . import x\n", encoding="utf-8")

    run = subprocess.run(
        [sys.executable, "-m", "tools.quality.determinism", "--root", str(tmp_path)],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    assert run.returncode == 1
    assert "python/pkg/mod.py:1:" in run.stdout
    assert "fine.py" not in run.stdout


def test_command_line_passes_a_clean_tree(tmp_path: Path) -> None:
    package = tmp_path / "python" / "pkg"
    package.mkdir(parents=True)
    (package / "mod.py").write_text("from . import x\n", encoding="utf-8")

    run = subprocess.run(
        [sys.executable, "-m", "tools.quality.determinism", "--root", str(tmp_path)],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    assert run.returncode == 0
    assert run.stdout == ""


def test_pipe_into_quiet_grep() -> None:
    reported = determinism.quiet_grep_pipes(
        "a.sh",
        "#!/usr/bin/env bash\nset -o pipefail\n"
        'printf \'%s\\n\' "${list[@]}" | grep -Fqx -- "$x"\n'
        'printf \'%s\\n\' "${list[@]}" | grep --quiet -- "$x"\n',
    )
    assert lines_of(reported) == ["a.sh:3", "a.sh:4"]
    assert "SIGPIPE" in reported[0].message
    assert "here-string" in reported[0].message

    accepted = determinism.quiet_grep_pipes("b.sh", 'grep -Fqx -- "$x" <<<"$list"\n')
    assert accepted == []


def quiet_lines(text: str, path: str = "x.sh") -> list[int]:
    return [finding.line for finding in determinism.quiet_grep_pipes(path, text)]


def test_quiet_grep_pipe_spellings() -> None:
    for spelling in (
        "cmd | grep -q x",
        "cmd|grep -q x",
        "  cmd | grep -qE 'x'",
        "cmd | grep -E -q x",
        "cmd | grep -qxF -- x",
        "cmd | grep -Fqx x",
        "cmd | grep --quiet x",
        "cmd | grep --silent x",
        "cmd | command grep -q x",
        "a | b | grep -q x",
        "if cmd | grep -q x; then :; fi",
        "cmd |& grep -q x",
    ):
        assert quiet_lines(spelling + "\n") == [1], spelling


def test_quiet_grep_pipe_across_lines() -> None:
    assert quiet_lines("cmd \\\n  | grep -q x\n") == [2]
    assert quiet_lines("cmd |\n  grep -q x\n") == [2]
    assert quiet_lines("cmd | \\\n  grep -q x\n") == [2]
    assert quiet_lines("cmd |  # note\n\n  grep -q x\n") == [3]


def test_quiet_grep_forms_that_are_not_a_pipe_are_accepted() -> None:
    for accepted in (
        "grep -q x file",
        'grep -q x <<<"$y"',
        "grep -q x < <(cmd)",
        "cmd || grep -q x",
        "cmd | grep x",
        "cmd | grep -E -e x",
        "cmd | grep -- -q",
        "cmd | grep 'a -q'",
        "cmd | grep -v x | wc -l",
        "cmd | egrep -q x",
        "cmd | mygrep -q x",
        "# cmd | grep -q x",
        "cmd # | grep -q x",
        "echo 'a | grep -q x'",
        'echo "a | grep -q x"',
        "cmd |\n",
    ):
        assert quiet_lines(accepted + "\n") == [], accepted


def test_quiet_grep_in_a_heredoc_is_text_not_a_command() -> None:
    text = "cat <<'EOF'\ncmd | grep -q x\nEOF\ncmd | grep -q y\n"
    assert quiet_lines(text) == [4]
    dashed = "cat <<-EOF\n\tcmd | grep -q x\n\tEOF\n"
    assert quiet_lines(dashed) == []


def test_quiet_grep_after_quoted_text_that_looks_like_a_comment() -> None:
    for text in (
        'echo "a #b" | grep -q x',
        "echo 'a #b' | grep -q x",
        'echo "say \\"hi\\" #b" | grep -q x',
        "echo a\\ #b | grep -q x",
    ):
        assert quiet_lines(text + "\n") == [1], text
    assert quiet_lines('echo "a" # "b" | grep -q x\n') == []


def test_quoted_heredoc_marker_does_not_swallow_later_lines() -> None:
    for first in (
        "grep -q '<<EOF' f",
        'echo "<<EOF"',
        "echo '<<-EOF' >/dev/null",
    ):
        text = first + "\ncmd | grep -q x\n"
        assert quiet_lines(text) == [2], first
    after_comment = "# cat <<EOF\ncmd | grep -q x\n"
    assert quiet_lines(after_comment) == [2]


def test_quiet_grep_pipe_found_through_scan_of_a_synthetic_tree(
    tmp_path: Path,
) -> None:
    (tmp_path / "a.sh").write_text(
        "#!/usr/bin/env bash\nset -o pipefail\n"
        'printf \'%s\\n\' "${list[@]}" | grep -Fqx -- "$x"\n',
        encoding="utf-8",
    )
    (tmp_path / "b.sh").write_text('grep -Fqx -- "$x" <<<"$list"\n', encoding="utf-8")

    named = ["quiet-grep-pipes"]
    assert lines_of(determinism.scan(tmp_path, named)) == ["a.sh:3"]

    run = run_cli("--root", str(tmp_path), "--scan", "quiet-grep-pipes")
    assert run.returncode == 1
    assert "a.sh:3:" in run.stdout
    assert "b.sh" not in run.stdout


def test_quiet_grep_pipes_are_read_in_shell_scripts_only() -> None:
    text = "cmd | grep -q x\n"
    assert quiet_lines(text, "tools/run.sh") == [1]
    assert quiet_lines(text, "docs/guide.md") == []
    assert quiet_lines(text, "tools/run.py") == []


def retry_lines(path: str, text: str) -> list[int]:
    return [finding.line for finding in determinism.retry_settings(path, text)]


def test_retry_settings() -> None:
    reported = {
        ".bazelrc": "build --config=ci\ntest --flaky_test_attempts=2\n",
        "native/pkg/BUILD.bazel": 'cc_test(\n    name = "t",\n    flaky = True,\n)\n',
        "pyproject.toml": '[tool.pytest.ini_options]\naddopts = "-ra --reruns 2"\n',
        "tools/bazel/python/requirements.in": "pytest\npytest-rerunfailures\n",
        "apps/web/playwright.config.ts": "export default {\n  retries: 2,\n};\n",
        "apps/web/vite.config.ts": "export default {\n  test: {\n    retry: 2,\n  },\n};\n",
    }
    expected = {
        ".bazelrc": [2],
        "native/pkg/BUILD.bazel": [3],
        "pyproject.toml": [2],
        "tools/bazel/python/requirements.in": [2],
        "apps/web/playwright.config.ts": [2],
        "apps/web/vite.config.ts": [3],
    }
    for path, text in reported.items():
        assert retry_lines(path, text) == expected[path], path
    found = determinism.retry_settings(".bazelrc", reported[".bazelrc"])
    assert "first attempt" in found[0].message

    dockerfile = "FROM scratch\nHEALTHCHECK --retries=3 CMD true\n"
    assert retry_lines("containers/app.Dockerfile", dockerfile) == []
    assert retry_lines("Dockerfile", dockerfile) == []


def test_retry_settings_of_zero_attempts_are_accepted() -> None:
    for path, text in (
        (".bazelrc", "test --flaky_test_attempts=1\n"),
        (".bazelrc", "test --flaky_test_attempts 1\n"),
        ("BUILD.bazel", "cc_test(name = 't', flaky = False)\n"),
        ("pyproject.toml", 'addopts = "--reruns 0"\n'),
        ("pyproject.toml", 'addopts = "--reruns=0"\n'),
        ("pyproject.toml", 'addopts = "--reruns-delay 2"\n'),
        ("playwright.config.ts", "  retries: 0,\n"),
        ("playwright.config.ts", "  retries:0\n"),
        ("vitest.config.ts", "  retry: 0,\n"),
        ("vitest.config.ts", "  retry: false,\n"),
    ):
        assert retry_lines(path, text) == [], (path, text)


def test_retry_settings_by_bazel_spelling() -> None:
    for path, text in (
        (".bazelrc", "test --flaky_test_attempts=3\n"),
        (".bazelrc", "test --flaky_test_attempts 2\n"),
        (".bazelrc", "test:ci --flaky_test_attempts=default\n"),
        (".bazelrc", "test:ci --flaky_test_attempts=2  # retry\n"),
        ("ci.bazelrc", "test --flaky_test_attempts=2\n"),
        (".bazelrc.user", "test --flaky_test_attempts=2\n"),
        ("tools/bazel/BUILD", "py_test(name = 't', flaky = True)\n"),
        ("tools/bazel/cc.bzl", "    native.cc_test(flaky=True)\n"),
        ("tools/bazel/cc.bzl", "    kwargs['flaky_test_attempts'] = 2\n"),
    ):
        assert retry_lines(path, text) == [1], (path, text)


def test_retry_settings_for_pytest() -> None:
    for path, text in (
        ("pyproject.toml", 'addopts = ["--reruns", "2"]\n'),
        ("pyproject.toml", 'addopts = "--reruns=2"\n'),
        ("pyproject.toml", 'addopts = "--reruns"\n'),
        ("pyproject.toml", 'addopts = "--retries 3"\n'),
        ("pytest.ini", "[pytest]\naddopts = --reruns 1\n"),
        ("tox.ini", "[pytest]\nreruns = 2\n"),
        ("setup.cfg", "[tool:pytest]\naddopts = --reruns 5\n"),
        (
            "conftest.py",
            "def pytest_configure(config):\n    config.option.reruns = 2\n",
        ),
        ("pyproject.toml", 'dev = ["pytest-rerunfailures>=14"]\n'),
        ("pyproject.toml", 'dev = ["pytest_rerunfailures"]\n'),
        ("pyproject.toml", 'dev = ["pytest-retry==1.6"]\n'),
        ("pyproject.toml", 'dev = ["flaky>=3"]\n'),
        ("requirements-dev.txt", "pytest-rerunfailures==14.0\n"),
        ("requirements_lock.txt", "pytest-rerunfailures==14.0 \\\n"),
        ("tools/dev/check-requirements.txt", "flaky\n"),
        (
            "pyproject.toml",
            'dev = [\n    "pytest",\n    "flaky ; python_version>\'3\'",\n]\n',
        ),
    ):
        assert retry_lines(path, text) != [], (path, text)
    assert retry_lines("pyproject.toml", 'dev = [\n  "pytest",\n  "flaky",\n]\n') == [3]


def test_retry_settings_by_javascript_spelling() -> None:
    for path, text in (
        ("playwright.config.ts", "  retries: process.env.CI ? 2 : 0,\n"),
        ("playwright.config.js", "  retries: process.env.CI ? 2 : 0\n"),
        ("playwright.config.mts", "  'retries': 1,\n"),
        ("playwright.config.ts", "  retries: RETRIES,\n"),
        ("playwright.config.ts", "  retries:\n    2,\n"),
        ("apps/web/vitest.config.ts", "export default { test: { retry: 3 } };\n"),
        ("apps/web/vitest.config.ts", "  retry: process.env.CI ? 2 : 0,\n"),
        ("vite.config.mjs", "  retry: 2,\n"),
        ("vitest.workspace.ts", "  retry: 2,\n"),
        ("vitest.config.ts", "  retry: { count: 2 },\n"),
    ):
        assert retry_lines(path, text) == [1], (path, text)


def test_retry_settings_in_comments_and_other_files_are_accepted() -> None:
    for path, text in (
        (".bazelrc", "# test --flaky_test_attempts=2\n"),
        ("BUILD.bazel", "# flaky = True\n"),
        ("pyproject.toml", '# addopts = "--reruns 2"\n'),
        ("pyproject.toml", 'description = "no flaky tests"\n'),
        ("pyproject.toml", 'dev = ["pytest-xdist"]\n'),
        ("requirements.in", "# pytest-rerunfailures\n"),
        ("playwright.config.ts", "  // retries: 2,\n"),
        ("playwright.config.ts", "  /* retries: 2, */\n"),
        ("playwright.config.ts", "  /*\n   * retries: 2,\n   */\n"),
        ("vite.config.ts", "  retry: 0, // not retry: 2\n"),
        ("docs/ci.md", "Set `retries: 2` or --flaky_test_attempts=2.\n"),
        ("README.md", "pytest-rerunfailures\n"),
        ("tools/run.sh", "bazel test --flaky_test_attempts=2\n"),
        ("apps/web/src/retry.ts", "const options = { retries: 2 };\n"),
        ("apps/web/server.config.ts", "retries: 2,\n"),
        ("uv.lock", 'name = "pytest-rerunfailures"\n'),
    ):
        assert retry_lines(path, text) == [], (path, text)


def test_retry_settings_in_the_quoted_ini_form() -> None:
    table = "[tool.pytest.ini_options]\n"
    for count in ('"2"', "'2'", "2"):
        text = f"{table}reruns = {count}\n"
        assert retry_lines("pyproject.toml", text) == [2], count
    assert retry_lines("pyproject.toml", f'{table}reruns = "0"\n') == []
    assert retry_lines("pyproject.toml", f"{table}reruns = '0'\n") == []


def test_retry_settings_of_a_bazel_boolean() -> None:
    assert retry_lines("BUILD.bazel", "cc_test(name = 't', flaky = 1)\n") == [1]
    assert retry_lines("BUILD.bazel", "cc_test(name = 't', flaky=1,)\n") == [1]
    for text in ("flaky = 0", "flaky = False", "flaky = 10", "flaky = None"):
        assert retry_lines("BUILD.bazel", f"cc_test({text})\n") == [], text


def test_retry_settings_in_a_config_with_an_extra_name_part() -> None:
    for path in (
        "apps/web/vitest.config.e2e.ts",
        "apps/web/playwright.config.ci.ts",
        "apps/web/vite.config.prod.mts",
        "apps/web/vitest.config.unit.browser.ts",
    ):
        assert retry_lines(path, "  retries: 2,\n") == [1], path
        assert retry_lines(path, "  retries: 0,\n") == [], path
    for path in (
        "apps/web/vite.config.ts.bak",
        "apps/web/server.config.e2e.ts",
        "apps/web/playwright.configs.ts",
    ):
        assert retry_lines(path, "  retries: 2,\n") == [], path


def test_pip_retries_are_no_test_retry() -> None:
    pip = "install_command = pip install --retries 10 {opts} {packages}\n"
    tox = f"[testenv]\n{pip}commands = pytest\n"
    assert retry_lines("tox.ini", tox) == []
    assert (
        retry_lines(
            "tox.ini", "[testenv]\ninstall_command = uv pip install --retries 3\n"
        )
        == []
    )
    assert retry_lines("tox.ini", f"[pytest]\n{pip}") == []
    assert (
        retry_lines("pyproject.toml", f'[tool.tox]\nlegacy_tox_ini = "{pip}"\n') == []
    )
    assert retry_lines("setup.cfg", f"[metadata]\n{pip}") == []
    assert retry_lines("pyproject.toml", "[tool.uv]\npip = '--retries 5'\n") == []
    assert retry_lines("conftest.py", "# pip install --retries 5\n") == []


def test_pytest_options_are_read_where_pytest_is_given_them() -> None:
    for path, text, line in (
        ("pyproject.toml", '[tool.pytest.ini_options]\naddopts = "--reruns 2"\n', 2),
        (
            "pyproject.toml",
            '[tool.pytest.ini_options]\naddopts = [\n  "--reruns", "2",\n]\n',
            3,
        ),
        ("pyproject.toml", '[tool.pytest.ini_options]\nx = ["--retries=2"]\n', 2),
        ("setup.cfg", "[tool:pytest]\naddopts =\n    -ra\n    --reruns 2\n", 4),
        ("setup.cfg", "[tool:pytest]\nx = --retries 3\n", 2),
        ("tox.ini", "[pytest]\nx = --reruns 2\n", 2),
        ("tox.ini", "[testenv]\ncommands = pytest --reruns 2 {posargs}\n", 2),
        ("tox.ini", "[testenv]\nsetenv = PYTEST_ADDOPTS=--reruns 2\n", 2),
        ("pytest.ini", "[pytest]\nfoo = --reruns 2\n", 2),
        ("conftest.py", 'def f():\n    pytest.main(["--reruns", "2"])\n', 2),
    ):
        assert retry_lines(path, text) == [line], (path, text)


def test_a_retry_plugin_is_read_in_a_dependency_position_only() -> None:
    reported = (
        ("pyproject.toml", '[project]\ndependencies = ["flaky>=3"]\n', 2),
        ("pyproject.toml", '[project]\ndependencies = [\n  "x",\n  "flaky",\n]\n', 4),
        (
            "pyproject.toml",
            '[project.optional-dependencies]\ntest = ["pytest-retry"]\n',
            2,
        ),
        (
            "pyproject.toml",
            '[dependency-groups]\ndev = [\n  "pytest-rerunfailures",\n]\n',
            3,
        ),
        ("pyproject.toml", '[tool.uv]\ndev-dependencies = ["flaky"]\n', 2),
        ("pyproject.toml", '[build-system]\nrequires = ["flaky"]\n', 2),
        ("pyproject.toml", '[tool.poetry.group.dev.dependencies]\nflaky = "^3"\n', 2),
        ("setup.cfg", "[options]\ninstall_requires =\n    x\n    flaky>=3\n", 4),
        ("setup.cfg", "[options.extras_require]\ntest =\n    pytest-retry\n", 3),
        ("setup.cfg", "[options]\ntests_require = pytest-rerunfailures\n", 2),
        ("tox.ini", "[testenv]\ndeps =\n    pytest\n    pytest-rerunfailures\n", 4),
        ("tox.ini", "[testenv:py312]\ndeps = flaky\n", 2),
        ("requirements.in", "pytest\nflaky\n", 2),
        ("tools/bazel/python/requirements.in", "pytest-retry==1.6\n", 1),
    )
    for path, text, line in reported:
        assert retry_lines(path, text) == [line], (path, text)


def test_prose_and_keywords_are_no_retry_plugin() -> None:
    for path, text in (
        ("pyproject.toml", '[project]\ndescription = "Flaky, but fixed"\n'),
        ("pyproject.toml", '[project]\nkeywords = ["flaky", "tests"]\n'),
        ("pyproject.toml", '[project]\nkeywords = [\n  "flaky",\n]\n'),
        ("pyproject.toml", '[project]\nname = "flaky"\n'),
        ("pyproject.toml", '[tool.x]\nnote = "flaky"\n'),
        ("setup.cfg", "[metadata]\ndescription = flaky tests\nkeywords =\n    flaky\n"),
        ("tox.ini", "[testenv]\ndescription = flaky\ncommands = echo flaky\n"),
        ("pyproject.toml.in", "flaky\n"),
        ("config/app.toml.in", 'dependencies = ["pytest-rerunfailures"]\n'),
        ("tools/dev/setup.cfg.in", "pytest-retry\n"),
        ("notes.in", "flaky\n"),
    ):
        assert retry_lines(path, text) == [], (path, text)


def test_retry_settings_found_through_scan_of_a_synthetic_tree(
    tmp_path: Path,
) -> None:
    (tmp_path / ".bazelrc").write_text(
        "test --flaky_test_attempts=2\n", encoding="utf-8"
    )
    web = tmp_path / "apps" / "web"
    web.mkdir(parents=True)
    (web / "playwright.config.ts").write_text(
        "export default {\n  retries: 2,\n};\n", encoding="utf-8"
    )
    (web / "vitest.config.ts").write_text("retry: 0,\n", encoding="utf-8")

    named = ["test-retries"]
    assert lines_of(determinism.scan(tmp_path, named)) == [
        ".bazelrc:1",
        "apps/web/playwright.config.ts:2",
    ]
    run = run_cli("--root", str(tmp_path), "--scan", "test-retries")
    assert run.returncode == 1
    assert ".bazelrc:1:" in run.stdout
    assert "apps/web/playwright.config.ts:2:" in run.stdout
    assert "vitest.config.ts" not in run.stdout


def focused_lines(path: str, text: str) -> list[int]:
    return [finding.line for finding in determinism.focused_test_settings(path, text)]


def test_focused_tests() -> None:
    playwright = "apps/web/playwright.config.ts"
    vitest = "packages/shared/vitest.config.ts"

    # A Playwright config that forbids `.only` only under CI is reported at
    # the setting; `forbidOnly: true` is accepted, with or without comments.
    ci_only = 'export default {\n  forbidOnly: !!process.env["CI"],\n};\n'
    assert focused_lines(playwright, ci_only) == [2]
    assert (
        focused_lines(playwright, "export default {\n  forbidOnly: true,\n};\n") == []
    )
    assert focused_lines(
        playwright, "export default {\n  forbidOnly: false,\n};\n"
    ) == [2]
    commented = "// forbidOnly: true\nexport default {};\n"
    assert focused_lines(playwright, commented) == [1]
    assert focused_lines("apps/web/playwright.config.ci.ts", ci_only) == [2]

    # A Vitest config under apps/ or packages/ names `allowOnly: false`.
    without = 'export default defineConfig({\n  test: { include: ["a"] },\n});\n'
    assert focused_lines(vitest, without) == [1]
    allowing = (
        "export default defineConfig({\n  test: {\n    allowOnly: true,\n  },\n});\n"
    )
    assert focused_lines(vitest, allowing) == [3]
    refusing = (
        "export default defineConfig({\n  test: {\n    allowOnly: false,\n  },\n});\n"
    )
    assert focused_lines(vitest, refusing) == []
    assert focused_lines("apps/web/vitest.config.e2e.ts", without) == [1]

    # Other files, and a Vitest config outside apps/ and packages/, are not read.
    assert focused_lines("vitest.config.ts", without) == []
    assert focused_lines("apps/web/vite.config.ts", without) == []
    assert focused_lines("apps/web/src/vitest.config.md", without) == []


def test_focused_tests_found_through_scan_of_a_synthetic_tree(
    tmp_path: Path,
) -> None:
    web = tmp_path / "apps" / "web"
    shared = tmp_path / "packages" / "shared"
    web.mkdir(parents=True)
    shared.mkdir(parents=True)
    (web / "playwright.config.ts").write_text(
        'export default {\n  forbidOnly: !!process.env["CI"],\n};\n',
        encoding="utf-8",
    )
    (web / "vitest.config.ts").write_text(
        "export default { test: { allowOnly: false } };\n", encoding="utf-8"
    )
    (shared / "vitest.config.ts").write_text(
        "export default { test: {} };\n", encoding="utf-8"
    )

    assert lines_of(determinism.scan(tmp_path, ["focused-tests"])) == [
        "apps/web/playwright.config.ts:2",
        "packages/shared/vitest.config.ts:1",
    ]
    run = run_cli("--root", str(tmp_path), "--scan", "focused-tests")
    assert run.returncode == 1
    assert "apps/web/playwright.config.ts:2:" in run.stdout
    assert "packages/shared/vitest.config.ts:1:" in run.stdout
    assert "apps/web/vitest.config.ts" not in run.stdout


def run_cli(*arguments: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, "-m", "tools.quality.determinism", *arguments],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=False,
    )


def write_climbing_import(path: Path) -> None:
    """A module two directories below its package, importing with three dots,
    which climbs out of `python/pkg/`."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("from ... import x\n", encoding="utf-8")


def test_scans_are_registered_by_name() -> None:
    assert set(determinism.SCANS) == {
        "relative-imports",
        "quiet-grep-pipes",
        "test-retries",
        "focused-tests",
    }


def test_scan_selects_only_the_named_scan(tmp_path: Path) -> None:
    write_climbing_import(tmp_path / "python" / "pkg" / "a" / "mod.py")

    named = run_cli("--root", str(tmp_path), "--scan", "relative-imports")
    assert named.returncode == 1
    assert "python/pkg/a/mod.py:1:" in named.stdout

    assert determinism.scan(tmp_path, []) == []
    assert lines_of(determinism.scan(tmp_path, ["relative-imports"])) == [
        "python/pkg/a/mod.py:1"
    ]


def test_an_unknown_scan_is_refused(tmp_path: Path) -> None:
    write_climbing_import(tmp_path / "python" / "pkg" / "a" / "mod.py")

    run = run_cli("--root", str(tmp_path), "--scan", "no-such-scan")
    assert run.returncode != 0
    assert "invalid choice: 'no-such-scan'" in run.stderr
    assert "relative-imports" in run.stderr
    assert run.stdout == ""


def git(root: Path, *arguments: str) -> None:
    subprocess.run(
        ["git", "-C", str(root), *arguments], check=True, capture_output=True
    )


def test_a_git_tree_is_read_from_git_not_walked(tmp_path: Path) -> None:
    git(tmp_path, "init", "--quiet")
    (tmp_path / ".gitignore").write_text("python/pkg/ignored/\n", encoding="utf-8")
    write_climbing_import(tmp_path / "python" / "pkg" / "ignored" / "mod.py")
    write_climbing_import(tmp_path / "python" / "pkg" / "a" / "new.py")
    write_climbing_import(tmp_path / "python" / "pkg" / "b" / "tracked.py")
    git(tmp_path, "add", "python/pkg/b/tracked.py")

    found = lines_of(determinism.scan(tmp_path))
    assert found == ["python/pkg/a/new.py:1", "python/pkg/b/tracked.py:1"]


def test_a_failing_git_stops_the_command_rather_than_walking(tmp_path: Path) -> None:
    (tmp_path / ".git").write_text("", encoding="utf-8")
    write_climbing_import(tmp_path / "python" / "pkg" / "a" / "mod.py")

    run = run_cli("--root", str(tmp_path))
    assert run.returncode != 0
    assert run.stdout == ""
    assert "git ls-files failed" in run.stderr
    assert "fatal" in run.stderr
