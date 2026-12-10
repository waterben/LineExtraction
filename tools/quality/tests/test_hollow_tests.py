"""The hollow-test check: what it reports in a synthetic tree, and that the
baseline can only shrink."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

from tools.quality import hollow_tests


def names(text: str) -> list[str]:
    return hollow_tests.python_hollow(text)


def test_a_pytest_test_without_an_assertion_is_hollow() -> None:
    text = "def test_runs():\n    compute()\n\n\ndef test_checks():\n    assert compute() == 1\n"

    assert names(text) == ["test_runs"]


def test_an_existence_check_alone_is_hollow() -> None:
    text = (
        "def test_a(tmp_path):\n    assert callable(tmp_path)\n\n\n"
        "def test_b():\n    assert make() is not None\n\n\n"
        "def test_c():\n    assert True\n\n\n"
        "def test_d(tmp_path):\n    assert callable(tmp_path) and hasattr(tmp_path, 'x')\n\n\n"
        "def test_e(tmp_path):\n    assert callable(tmp_path)\n    assert make() == 2\n\n\n"
        "def test_f(tmp_path):\n    assert tmp_path.exists()\n"
    )

    assert names(text) == ["test_a", "test_b", "test_c", "test_d"]


def test_raises_fail_and_assertion_helpers_count() -> None:
    text = (
        "import pytest\n\n\n"
        "def test_a():\n    with pytest.raises(ValueError):\n        go()\n\n\n"
        "def test_b():\n    pytest.fail('no')\n\n\n"
        "def test_c():\n    assert_valid(go())\n\n\n"
        "def test_d():\n    raise AssertionError\n\n\n"
        "class TestK:\n    def test_e(self):\n        self.assertEqual(go(), 1)\n\n"
        "    def test_f(self):\n        go()\n"
    )

    assert names(text) == ["TestK.test_f"]


def test_delegation_to_an_asserting_function_passes() -> None:
    text = (
        "def check_it():\n    assert go() == 1\n\n\n"
        "def helper():\n    check_it()\n\n\n"
        "def test_a():\n    helper()\n\n\n"
        "def test_b(monkeypatch):\n    monkeypatch.setenv('A', '1')\n    test_a()\n\n\n"
        "def test_c():\n    other_module.run()\n"
    )

    assert names(text) == ["test_c"]


def test_fixtures_checked_calls_and_imported_helpers_are_not_hollow() -> None:
    text = (
        "import subprocess\nimport pytest\nfrom conftest import compare_outputs\n\n\n"
        "@pytest.fixture\ndef test_client():\n    return 1\n\n\n"
        "def test_a():\n    subprocess.run(['x'], check=True)\n\n\n"
        "def test_b():\n    compare_outputs(1, 2)\n\n\n"
        "def test_c():\n    subprocess.run(['x'])\n"
    )

    assert names(text) == ["test_c"]


def test_a_char_literal_with_a_prefix_does_not_break_a_body() -> None:
    text = "TEST(A, B) { wchar_t c = L'{'; EXPECT_EQ(1, 2); }\nTEST(A, C) { int n = 1'000; Go(); }\n"

    assert hollow_tests.cpp_hollow(text) == ["A.C"]


def test_only_test_functions_are_read() -> None:
    text = "def helper():\n    go()\n\n\ndef test_a():\n    def inner():\n        go()\n    assert go()\n"

    assert names(text) == []
    assert names("def broken(:\n") == []


def test_a_gtest_without_an_expectation_is_hollow() -> None:
    text = """
TEST(Suite, Runs) { Compute(); }

TEST(Suite, Expects) {
  EXPECT_EQ(Compute(), 1);
}

TEST_F(Fixture, Fails) {
  if (bad) { FAIL() << "no"; }
}

TEST(Suite, Existence) {
  auto p = Make();
  EXPECT_NE(p, nullptr);
  ASSERT_TRUE(true);
}

TEST(Suite, Helper) { CheckGreeting(Compute()); }

TEST(Suite, Commented) {
  // EXPECT_EQ(1, 2);
  const char* s = "ASSERT_TRUE(x)";
  Compute();
}
"""

    assert hollow_tests.cpp_hollow(text) == [
        "Suite.Runs",
        "Suite.Existence",
        "Suite.Commented",
    ]


def test_a_static_assert_and_a_templated_helper_can_fail() -> None:
    text = """
TEST(Suite, Static) { static_assert(Compute() == 1); }

TEST(Suite, Templated) { expect_refused<std::invalid_argument>([] { Go(); }, "x"); }

TEST(Suite, Compared) { Go(a < b, c > (d)); }
"""

    assert hollow_tests.cpp_hollow(text) == ["Suite.Compared"]


def test_a_shell_test_without_a_failure_path_is_hollow() -> None:
    assert hollow_tests.shell_hollow("#!/usr/bin/env bash\necho hi\n")
    assert not hollow_tests.shell_hollow("grep -q x f\n")
    assert not hollow_tests.shell_hollow("set -x -e\n")
    assert not hollow_tests.shell_hollow("cd d; set -e\n")
    assert not hollow_tests.shell_hollow("set -o pipefail -o errexit\n")
    assert hollow_tests.shell_hollow("set -u\nset -o pipefail\necho done\n")
    assert not hollow_tests.shell_hollow("run\nexit\n")
    assert hollow_tests.shell_hollow("# set -e\nexit 0\n")
    assert not hollow_tests.shell_hollow("#!/usr/bin/env bash\nset -euo pipefail\n")
    assert not hollow_tests.shell_hollow("set -o errexit\n")
    assert not hollow_tests.shell_hollow("fail() { exit 1; }\n")
    assert not hollow_tests.shell_hollow("check || exit\n")
    assert not hollow_tests.shell_hollow("trap 'x' ERR\n")
    assert not hollow_tests.shell_hollow('exit "$failures"\n')


def make_tree(root: Path, files: dict[str, str]) -> None:
    for name, text in files.items():
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)


HOLLOW = "def test_runs():\n    go()\n"


def test_a_baselined_test_passes(tmp_path: Path) -> None:
    make_tree(tmp_path, {"pkg/tests/test_a.py": HOLLOW})

    assert hollow_tests.compare(tmp_path, []) == (
        ["pkg/tests/test_a.py::test_runs"],
        [],
    )
    assert hollow_tests.compare(tmp_path, ["pkg/tests/test_a.py::test_runs"]) == (
        [],
        [],
    )


def test_a_stale_baseline_entry_is_reported(tmp_path: Path) -> None:
    make_tree(tmp_path, {"pkg/tests/test_a.py": "def test_runs():\n    assert go()\n"})

    assert hollow_tests.compare(tmp_path, ["pkg/tests/test_a.py::test_runs"]) == (
        [],
        ["pkg/tests/test_a.py::test_runs"],
    )


def test_each_kind_of_test_file_is_read(tmp_path: Path) -> None:
    make_tree(
        tmp_path,
        {
            "a/test_x.py": HOLLOW,
            "a/x_test.py": HOLLOW,
            "a/helper.py": HOLLOW,
            "n/x_test.cpp": "TEST(S, T) { Go(); }\n",
            "n/x.cpp": "TEST(S, T) { Go(); }\n",
            "s/x_test.sh": "echo hi\n",
            "s/x.sh": "echo hi\n",
        },
    )

    assert hollow_tests.compare(tmp_path, [])[0] == [
        "a/test_x.py::test_runs",
        "a/x_test.py::test_runs",
        "n/x_test.cpp::S.T",
        "s/x_test.sh",
    ]


def run(root: Path, *extra: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [
            sys.executable,
            "-m",
            "tools.quality.hollow_tests",
            "--root",
            str(root),
            *extra,
        ],
        capture_output=True,
        text=True,
        check=False,
    )


def test_the_command_reports_and_exits_one(tmp_path: Path) -> None:
    make_tree(tmp_path, {"a/test_x.py": HOLLOW})

    done = run(tmp_path)

    assert done.returncode == 1
    assert "a/test_x.py::test_runs" in done.stdout


def test_the_command_passes_with_the_baseline(tmp_path: Path) -> None:
    make_tree(
        tmp_path,
        {
            "a/test_x.py": HOLLOW,
            "tools/quality/hollow_tests_baseline.txt": "# held\na/test_x.py::test_runs\n",
        },
    )

    assert run(tmp_path).returncode == 0


def test_the_command_reports_a_stale_entry(tmp_path: Path) -> None:
    make_tree(
        tmp_path,
        {"tools/quality/hollow_tests_baseline.txt": "a/test_x.py::test_runs\n"},
    )

    done = run(tmp_path)

    assert done.returncode == 1
    assert "stale" in done.stdout
