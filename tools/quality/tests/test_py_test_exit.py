"""Tests for tools/quality/py_test_exit.py."""

from __future__ import annotations

from pathlib import Path

from tools.quality import py_test_exit

BUILD = """\
py_test(
    name = "test_a",
    srcs = ["tests/test_a.py"],
    main = "tests/test_a.py",
)

py_test(
    name = "test_b",
    srcs = ["tests/test_b.py"],
)
"""


def _tree(tmp_path: Path, a: str, b: str) -> Path:
    (tmp_path / "pkg/tests").mkdir(parents=True)
    (tmp_path / "pkg/BUILD.bazel").write_text(BUILD, encoding="utf-8")
    (tmp_path / "pkg/tests/test_a.py").write_text(a, encoding="utf-8")
    (tmp_path / "pkg/tests/test_b.py").write_text(b, encoding="utf-8")
    return tmp_path


def test_a_main_that_exits_with_the_status_passes(tmp_path: Path) -> None:
    root = _tree(
        tmp_path,
        "sys.exit(pytest.main([__file__]))\n",
        "raise SystemExit(pytest.main([__file__]))\n",
    )
    assert py_test_exit.findings(root, ["pkg/BUILD.bazel"]) == []


def test_a_main_that_drops_the_status_is_named(tmp_path: Path) -> None:
    root = _tree(
        tmp_path,
        "pytest.main([__file__])\n",
        "sys.exit(pytest.main([__file__]))\n",
    )
    problems = py_test_exit.findings(root, ["pkg/BUILD.bazel"])
    assert len(problems) == 1
    assert problems[0].startswith("pkg/tests/test_a.py: does not exit")


def test_the_main_falls_back_to_the_only_source(tmp_path: Path) -> None:
    root = _tree(tmp_path, "sys.exit(pytest.main([__file__]))\n", "pytest.main([])\n")
    problems = py_test_exit.findings(root, ["pkg/BUILD.bazel"])
    assert [p.split(":")[0] for p in problems] == ["pkg/tests/test_b.py"]


def test_a_missing_main_is_named(tmp_path: Path) -> None:
    root = _tree(tmp_path, "", "")
    (root / "pkg/tests/test_a.py").unlink()
    problems = py_test_exit.findings(root, ["pkg/BUILD.bazel"])
    assert problems[0] == "pkg/tests/test_a.py: the py_test main is missing"


def test_a_commented_out_wrapper_does_not_count(tmp_path: Path) -> None:
    root = _tree(
        tmp_path,
        "# sys.exit(pytest.main([__file__]))\npytest.main([__file__])\n",
        'HELP = "raise SystemExit(pytest.main([__file__]))"\npytest.main([__file__])\n',
    )
    assert len(py_test_exit.findings(root, ["pkg/BUILD.bazel"])) == 2


def test_a_wrapper_inside_a_main_guard_counts(tmp_path: Path) -> None:
    root = _tree(
        tmp_path,
        'if __name__ == "__main__":\n    sys.exit(pytest.main([__file__]))\n',
        'if __name__ == "__main__":\n    raise SystemExit(pytest.main(["-q", __file__]))\n',
    )
    assert py_test_exit.findings(root, ["pkg/BUILD.bazel"]) == []
