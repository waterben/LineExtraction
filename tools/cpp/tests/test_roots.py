"""tools/cpp/roots.py: the C++ roots, and the lists generated from them."""

from __future__ import annotations

import pytest

from tools.cpp import roots

WORKFLOW = """\
on:
  pull_request:
    paths:
      # cpp-roots:begin
      - "native/**"
      # cpp-roots:end
      - "tools/bazel/**"
  push:
    paths:
      # cpp-roots:begin
      - "libs/**"
      - "apps/**"
      # cpp-roots:end
"""


def test_the_roots_file_drops_comments_and_blanks() -> None:
    text = "# the roots\n\nlibs\napps/native  # the programs\n"
    assert roots.parse(text) == ["libs", "apps/native"]


@pytest.mark.parametrize(
    "text",
    [
        "",
        "# only a comment\n",
        "/abs\n",
        "libs/\n",
        "../up\n",
        "./libs\n",
        ".\n",
        "libs/*\n",
        "libs\nlibs\n",
        "libs\nlibs/edge\n",
    ],
)
def test_a_root_that_is_not_one_plain_directory_is_refused(text: str) -> None:
    with pytest.raises(roots.RootsError):
        roots.parse(text)


def test_the_roots_as_bazel_patterns_and_as_one_query() -> None:
    assert roots.patterns(["native", "libs"]) == ["//native/...", "//libs/..."]
    assert roots.universe(["native", "libs"]) == "//native/... + //libs/..."


def test_a_path_belongs_to_the_root_it_is_under() -> None:
    assert roots.root_of("libs/edge/src/edge.cpp", ["native", "libs"]) == "libs"
    assert roots.root_of("libsx/edge.cpp", ["libs"]) is None
    assert roots.root_of("libs", ["libs"]) is None


def test_the_header_filter_matches_a_root_and_a_virtual_include_copy() -> None:
    import re

    pattern = re.compile(roots.header_filter(["native", "apps/x.y"]))
    assert pattern.search("/work/native/a/include/a/a.hpp")
    assert pattern.search(
        "bazel-out/k8-fastbuild/bin/native/a/_virtual_includes/a/a/a.hpp"
    )
    assert pattern.search("apps/x.y/b/b.hpp")
    assert not pattern.search("apps/xzy/b/b.hpp")
    assert not pattern.search("external/googletest+/include/gtest/gtest.h")


def test_every_marked_list_is_rewritten_in_the_first_line_s_style() -> None:
    rewritten = roots.blocks(WORKFLOW, ["libs", "src/cpp"])
    assert rewritten == WORKFLOW.replace(
        '      - "native/**"\n',
        '      - "libs/**"\n      - "src/cpp/**"\n',
    ).replace(
        '      - "libs/**"\n      - "apps/**"\n      # cpp-roots:end',
        '      - "libs/**"\n      - "src/cpp/**"\n      # cpp-roots:end',
    )
    assert roots.blocks(rewritten, ["libs", "src/cpp"]) == rewritten


def test_a_toml_list_keeps_its_quotes_and_trailing_comma() -> None:
    text = "paths = [\n  # cpp-roots:begin\n  'native/**',\n  # cpp-roots:end\n]\n"
    assert roots.blocks(text, ["a", "b"]) == (
        "paths = [\n  # cpp-roots:begin\n  'a/**',\n  'b/**',\n  # cpp-roots:end\n]\n"
    )


@pytest.mark.parametrize(
    "text",
    ['# cpp-roots:begin\n- "native/**"\n', "# cpp-roots:begin\n# cpp-roots:end\n"],
)
def test_an_unclosed_or_empty_list_is_refused(text: str) -> None:
    with pytest.raises(roots.RootsError):
        roots.blocks(text, ["native"])


def test_the_committed_lists_name_the_roots() -> None:
    assert roots.regenerate(write=False) == []
