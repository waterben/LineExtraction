"""The Doxygen comment check: which headers it reads, and what it finds in a
header clang parses.

The cases that parse a header need clang++, which the C++ toolchain
installs; without it they are skipped, and the pure cases still run.
"""

from __future__ import annotations

import shutil
from pathlib import Path
from typing import Any

import pytest

from tools.cpp import doc_comments

CLANG = shutil.which("clang++")
needs_clang = pytest.mark.skipif(CLANG is None, reason="clang++ is not installed")


def test_headers_are_a_packages_include_and_src_headers_only() -> None:
    candidates = [
        "native/a/include/a/a.hpp",
        "native/a/include/a/c.h",
        "native/a/src/private.hpp",
        "native/a/src/a.cpp",
        "native/a/test/helper.hpp",
        "native/a.hpp",
        "other/b/include/b/b.hpp",
    ]
    assert doc_comments.headers(candidates, ["native"]) == [
        "native/a/include/a/a.hpp",
        "native/a/include/a/c.h",
        "native/a/src/private.hpp",
    ]


def test_grouped_lines_are_inside_a_group_and_closers_are_apart() -> None:
    text = "/// @brief A.\n/// @{\nint a;\nint b;\n/// @}\nint c;\n"
    inside, closing = doc_comments.grouped_lines(text)
    assert inside == {3, 4}
    assert closing == {5}


def test_dumps_reads_every_object_clang_prints() -> None:
    assert [
        n["kind"] for n in doc_comments.dumps('{"kind": "A"}\n{"kind": "B"}\n')
    ] == [
        "A",
        "B",
    ]


def _check(tmp_path: Path, text: str, name: str = "x.hpp") -> list[str]:
    assert CLANG is not None
    header = tmp_path / name
    header.write_text(text, encoding="utf-8")
    found = doc_comments.check_dump(doc_comments.dump(CLANG, header, []), header, text)
    found_text = [p.message for p in found]
    return found_text + doc_comments.warnings(CLANG, header, [])


@needs_clang
def test_a_documented_header_passes(tmp_path: Path) -> None:
    text = """#pragma once
/// @brief A namespace.
namespace example {
/// @brief A box.
/// @tparam T The value's type.
template <typename T>
class Box {
 public:
  /// @brief Makes a box.
  /// @param value The value.
  explicit Box(T value) : value_(value) {}
  /// @brief The value.
  /// @return The value.
  [[nodiscard]] T get() const { return value_; }
  /// @brief Sets a value.
  /// @param port The port.
  /// @param value The value.
  /// @{
  void set(int port, int value);
  void set(int port, double value);
  /// @}

 private:
  T value_;
  void hidden(int x);
};
namespace detail {
int internal(int x);
}  // namespace detail
}  // namespace example
"""
    assert _check(tmp_path, text) == []


@needs_clang
def test_a_missing_comment_brief_param_and_return_are_found(tmp_path: Path) -> None:
    text = """#pragma once
namespace example {
struct Plain {
  int field;
};
/// Adds two numbers, the old way.
int add(int a, int b);
/// @brief Adds two numbers.
/// @param a The first.
int add2(int a, int b);
}  // namespace example
"""
    assert _check(tmp_path, text) == [
        "Plain has no /// comment",
        "field has no /// comment",
        "the comment on add does not open with @brief",
        "add: no @param for a",
        "add: no @param for b",
        "add returns a value but has no @return",
        "add2: no @param for b",
        "add2 returns a value but has no @return",
    ]


@needs_clang
def test_a_macro_from_another_file_does_not_hide_what_follows_it(
    tmp_path: Path,
) -> None:
    (tmp_path / "macros.hpp").write_text(
        "#pragma once\n#define OTHER_DEPTH 5\n#define OTHER_DECLARE(name) int name()\n",
        encoding="utf-8",
    )
    text = """#pragma once
#include "macros.hpp"
namespace example {
/// @brief The depth.
constexpr int depth = OTHER_DEPTH;
int afterValue();
/// @brief A struct.
struct Holder {
  int field = OTHER_DEPTH;
  int next;
};
OTHER_DECLARE(made);
}  // namespace example
"""
    assert _check(tmp_path, text) == [
        "afterValue has no /// comment",
        "field has no /// comment",
        "next has no /// comment",
        "made has no /// comment",
    ]


def test_locations_are_filled_in_from_the_one_written_before() -> None:
    dump: dict[str, Any] = {
        "loc": {"offset": 1, "file": "x.hpp", "line": 3},
        "range": {
            "begin": {
                "spellingLoc": {"offset": 2, "file": "other.h", "line": 9},
                "expansionLoc": {"offset": 3, "file": "x.hpp", "line": 4},
            },
            "end": {"offset": 4},
        },
        "inner": [{"loc": {"offset": 5, "includedFrom": {"file": "main.cpp"}}}],
    }
    doc_comments.resolve_locations(dump)
    assert dump["range"]["end"] == {"offset": 4, "file": "x.hpp", "line": 4}
    assert dump["inner"][0]["loc"]["file"] == "x.hpp"


def test_outer_namespaces_are_the_file_scope_ones_outside_comments() -> None:
    text = """namespace a {
namespace detail {}
}  // namespace a
// namespace commented {
namespace b::c {
const char* brace = "{";
}
/* namespace hidden { */
namespace {}
namespace a {}
"""
    assert doc_comments.outer_namespaces(text) == ["a", "b"]


@needs_clang
def test_every_namespace_a_header_opens_is_checked(tmp_path: Path) -> None:
    text = """#pragma once
namespace first {
/// @brief Documented.
int one();
}  // namespace first
namespace second {
int two();
}  // namespace second
"""
    assert _check(tmp_path, text) == [
        "one returns a value but has no @return",
        "two has no /// comment",
    ]


@needs_clang
def test_a_template_parameter_needs_its_tparam(tmp_path: Path) -> None:
    text = """#pragma once
namespace example {
/// @brief Does nothing.
/// @param value The value.
template <typename T>
void ignore(T value) {}
}  // namespace example
"""
    assert _check(tmp_path, text) == ["ignore: no @tparam for T"]


@needs_clang
def test_a_class_template_used_in_its_header_is_checked_once(tmp_path: Path) -> None:
    text = """#pragma once
namespace example {
/// @brief A value in a box.
/// @tparam T The value's type.
template <typename T>
class Box {
 public:
  /// @brief The value.
  /// @return It.
  [[nodiscard]] constexpr T get() const { return value_; }

 private:
  T value_{};
};

/// @brief A struct holding a box, which instantiates the template.
struct Holder {
  /// @brief The box.
  Box<int> box;
  /// @brief Its value.
  /// @return The value.
  [[nodiscard]] constexpr int get() const { return box.get(); }
};
}  // namespace example
"""
    assert _check(tmp_path, text) == []


@needs_clang
def test_a_function_template_used_in_its_header_is_checked_once(tmp_path: Path) -> None:
    text = """#pragma once
namespace example {
/// @brief Gives the value back.
/// @tparam T The value's type.
/// @param value The value.
/// @return The value.
template <typename T>
T same(T value) {
  return value;
}
/// @brief One.
/// @return One.
inline int one() { return same(1); }
}  // namespace example
"""
    assert _check(tmp_path, text) == []


@needs_clang
def test_clang_rejects_a_param_naming_no_parameter(tmp_path: Path) -> None:
    text = """#pragma once
namespace example {
/// @brief Does nothing.
/// @param wrong Not a parameter.
void nothing(int right);
}  // namespace example
"""
    found = _check(tmp_path, text)
    assert found[0] == "nothing: no @param for right"
    assert len(found) == 2
    assert "parameter 'wrong' not found" in found[1]


@needs_clang
def test_a_c_header_is_read_as_c(tmp_path: Path) -> None:
    text = """#pragma once
/// @brief A view.
typedef struct example_view {
  /// @brief The first byte.
  const char* data;
  unsigned long size;
} example_view;
"""
    assert _check(tmp_path, text, "x.h") == ["size has no /// comment"]


def test_dependency_flags_resolve_include_paths_against_the_execroot() -> None:
    database = [
        {
            "directory": "/exec",
            "arguments": [
                "clang",
                "-Iexternal/eigen",
                "-isystem",
                "bazel-out/k8/bin/external/opencv/include",
                "-iquote",
                ".",
                "-DNDEBUG",
                "-c",
                "libs/x/src/x.cpp",
            ],
        },
        {
            "directory": "/exec",
            "arguments": ["clang", "-I/abs/include", "-Iexternal/eigen", "-DNDEBUG"],
        },
    ]
    assert doc_comments.dependency_flags(database) == [
        "-I/exec/external/eigen",
        "-isystem/exec/bazel-out/k8/bin/external/opencv/include",
        "-I/exec",
        "-DNDEBUG",
        "-I/abs/include",
    ]


@needs_clang
def test_a_wrapper_finds_the_library_header_of_its_own_name(tmp_path: Path) -> None:
    assert CLANG is not None
    library = tmp_path / "library"
    library.mkdir()
    (library / "lib.hpp").write_text("inline int libraryCall() { return 1; }\n")
    wrapper = tmp_path / "wrapper" / "lib.hpp"
    wrapper.parent.mkdir()
    wrapper.write_text(
        "#pragma once\n#include <lib.hpp>\n"
        "namespace a {\n/// @brief The call's result.\n"
        "inline const int result = libraryCall();\n}\n"
    )
    for option in ("-I", "-isystem"):
        text = doc_comments.dump(CLANG, wrapper, [], [f"{option}{library}"])
        assert "libraryCall" in text


def test_a_finding_key_drops_its_line_and_column() -> None:
    assert (
        doc_comments.finding_key("libs/a/include/a/x.hpp:12: f has no /// comment")
        == "libs/a/include/a/x.hpp: f has no /// comment"
    )
    assert (
        doc_comments.finding_key("libs/a/x.hpp:3:7: warning: bad [-Wdocumentation]")
        == "libs/a/x.hpp: warning: bad [-Wdocumentation]"
    )


def test_the_baseline_accepts_listed_findings_and_names_new_and_gone_ones() -> None:
    accepted = ["a.hpp: f has no /// comment", "b.hpp: g has no /// comment"]
    keys = ["a.hpp: f has no /// comment", "a.hpp: f has no /// comment"]
    new, gone = doc_comments.against_baseline(keys, accepted)
    # A second finding of one kind is new, though the baseline lists the kind.
    assert new == ["a.hpp: f has no /// comment"]
    assert gone == ["b.hpp: g has no /// comment"]


def test_the_baseline_text_reads_back_as_its_findings(tmp_path: Path) -> None:
    path = tmp_path / "baseline.txt"
    path.write_text(doc_comments.baseline_text(["b: y", "a: x"]), encoding="utf-8")
    assert doc_comments.read_baseline(path) == ["a: x", "b: y"]
