---
name: cpp-governance
description: "C++ coding rules for the repository's C++ packages, under the C++ roots in tools/cpp/roots.txt: banned APIs, required patterns, naming, headers and includes, warnings and clang-tidy, NOLINT. Use when: writing C++ code, reviewing C++ code, checking banned APIs, raw new or delete, malloc, C-style casts, reinterpret_cast, using namespace, macros, globals and static initialization, include rules, naming conventions, exceptions, threads, a clang-tidy finding, a compiler warning, a NOLINT comment."
paths: ["**/*.cpp", "**/*.hpp", "**/*.cc", "**/*.h"]
metadata:
  module: cpp
---

# C++ governance rules

Banned APIs, required patterns and coding standards for the C++ under the
C++ roots (`tools/cpp/roots.txt`, `libs/` here), built as
C++20. See
[rationale and alternatives](../../../.agents/skills/cpp-governance/references/rationale.md)
for the reasoning behind each rule.

**Most of this is enforced, not advised.** `.clang-tidy` turns on the
`bugprone`, `cert`, `clang-analyzer`, `cppcoreguidelines`, `google`,
`modernize`, `performance`, `portability` and `readability` families with
`WarningsAsErrors: '*'`, and `make typecheck-cpp` fails on any finding.
`-Wall -Wextra -Wpedantic` are on for every target the `project_cc_*`
macros make, in every build, and CI makes them errors. The tables below
name the check that catches each rule; a rule with none is held in review.

## When to use

- Writing new C++ code
- Reviewing C++ code for standards compliance
- Deciding what to do about a clang-tidy finding or a warning

## Banned practices

### Memory and ownership

| Banned | Use instead | Caught by |
| --- | --- | --- |
| Raw `new` / `delete` | `std::make_unique<T>()`, `std::make_shared<T>()`, a container | `cppcoreguidelines-owning-memory` |
| `malloc` / `calloc` / `realloc` / `free` | A container or a smart pointer | `cppcoreguidelines-no-malloc` |
| A raw owning pointer | `std::unique_ptr<T>`, or `std::shared_ptr<T>` for real shared ownership | `cppcoreguidelines-owning-memory` |
| Pointer arithmetic, C arrays | `std::span`, `std::array`, `std::vector` | `cppcoreguidelines-pro-bounds-pointer-arithmetic`, `modernize-avoid-c-arrays` |

`native/lineextraction/cli/main.cpp` wraps `argv` in a `std::span` for
exactly the last row.

### Language features

| Banned | Use instead | Caught by |
| --- | --- | --- |
| C-style casts `(int)x` | `static_cast<int>(x)`; `const_cast` and `reinterpret_cast` only with a reason | `cppcoreguidelines-pro-type-cstyle-cast`, `google-readability-casting` |
| `goto` | Loops, early returns, RAII | `cppcoreguidelines-avoid-goto` |
| `std::bind` | A lambda | `modernize-avoid-bind` |
| `printf` and other C varargs | `std::cout`, `std::cerr`, a formatter | `cppcoreguidelines-pro-type-vararg` |
| `#define` for a constant or a function | `constexpr`, an `inline` function, a template | `cppcoreguidelines-macro-usage` |
| `using namespace X;` | `X::symbol`, or an alias `namespace fs = std::filesystem;` in a `.cpp` | `google-build-using-namespace` |
| A single-argument constructor without `explicit` | `explicit` | `google-explicit-constructor` |
| `assert()` in library code | An exception, or a returned `std::optional` | review |

A macro is only for what the preprocessor alone can do: a `defines` value a
feature flag sets (`STRICT_NAMES`), tested with `#if defined(...)`.

### Build rules

| Banned | Use instead | Caught by |
| --- | --- | --- |
| `cc_library` loaded from `@rules_cc` | `project_cc_library` | review |
| `cc_binary` loaded from `@rules_cc` | `project_cc_binary`, `project_cc_benchmarks` | review |
| `cc_test` loaded from `@rules_cc` | `project_cc_tests` | review |
| A source file no target compiles | Put it under `src/`, `test/` or `bench/`, or name it in `srcs` | `make typecheck-cpp` fails on it |

The macros live in `tools/bazel/cc.bzl`; `bazel-patterns` explains them.
There are no exceptions under the C++ roots.

## Required patterns

### Every header

```cpp
#pragma once

#include <string>
#include <string_view>

/// @brief What the package is for, once per package.
namespace <pkg> {

/// @brief What it does, in one sentence.
///
/// The detail a caller needs, if there is any.
///
/// @param name What the parameter is.
/// @return What it returns.
/// @throws std::invalid_argument When it throws, and why.
[[nodiscard]] std::string greet(std::string_view name);

}  // namespace <pkg>
```

- `#pragma once`, never an `#ifndef` guard.
- **The namespace is the package's identifier**, `lineextraction` in the
  example. Nothing goes in the global namespace
  (`google-global-names-in-headers` catches the header case).
- **Include what you use.** Every header includes its own dependencies and
  compiles on its own.
- **A Doxygen comment on every public declaration**, and one on the
  package's namespace, written after `///` in this order: `@brief` with the
  one-sentence summary; a paragraph for the detail, if there is any, after
  an empty `///` line; then `@tparam` for every template parameter, `@param`
  for every parameter, `@return` for a function that returns a value,
  `@throws` for each exception it throws on purpose, and `@note` for what a
  caller must not miss. A field, a type alias or an enumeration needs only
  its `@brief`, which may sit after the member as `///<`. An enumerator, a
  destructor, a defaulted or deleted function, a friend, a private or
  protected member, a `detail` namespace's and an override's (which
  inherits its base's) need none, but any comment they carry has the same
  form. A plain `//` comment is for the implementation, never a
  declaration's documentation. Overloads that differ only in a type, such
  as one setter per value type, share one comment as a member group: the
  comment ends with `/// @{` and the group with `/// @}`, and every name the
  comment's `@param`s use is a name each member declares.
- **`make doc-check-cpp` holds every header to that.** It parses each header
  under a package's `include/` and `src/` with clang
  (`tools/cpp/doc_comments.py`), with the include paths Bazel's compile
  actions use, and fails on a public declaration without a comment, a
  comment that does not open with `@brief`, a parameter without its
  `@param` or `@tparam`, and a function returning a value without its
  `@return`. clang's `-Wdocumentation`, run by the same check and by
  `make typecheck-cpp` over every source, rejects an `@param` that names no
  parameter and an `@return` on a `void` function. The library's headers
  predate the check, so `tools/cpp/doc-comments-baseline.txt` lists the
  findings it accepts; the list only shrinks.
- **`[[nodiscard]]`** where ignoring the result is a bug
  (`modernize-use-nodiscard`). A test that only expects a throw discards it
  explicitly: `EXPECT_THROW((void)greet(""), std::invalid_argument);`.
- **`make docs-cpp` holds the comments to that as well.** It builds the
  API reference from them and fails on a malformed comment, an undocumented
  parameter, or a public declaration or namespace without a comment.

### Every source file

```cpp
#include "<pkg>/greet.hpp"  // its own header first

#include <stdexcept>         // then the standard library

#include "<other>/x.hpp"     // then everything else: another package, a dependency

namespace <pkg> {
namespace {
// Helpers the header does not declare.
}  // namespace

// ... the definitions
}  // namespace <pkg>
```

- **Include a header by its package path,** `"<pkg>/greet.hpp"`, which the
  library's `strip_include_prefix` makes resolvable everywhere. Never a
  relative `"../include/..."`, and never a header of another package its
  target does not depend on: Bazel refuses that as an undeclared inclusion.
- The three include blocks are `.clang-format`'s `IncludeBlocks: Regroup`;
  `make format-cpp` sorts them.
- A helper used by one file lives in an anonymous namespace there, not in the
  header.

### Errors

Exceptions are the error path: a precondition the caller broke throws a
standard exception (`std::invalid_argument`, `std::out_of_range`) whose
message names the bad value, and the header's comment says so. A result that
may legitimately be absent is a `std::optional`, not a sentinel. Never
swallow an exception to keep going; `bugprone-empty-catch` flags the empty
handler.

## Naming conventions

Types are `CamelCase`; everything callable or storable is `snake_case`, the
way the standard library spells it. Nothing configures
`readability-identifier-naming`, so this is held in review, and the example
package is the reference.

| Element | Convention | Example |
| --- | --- | --- |
| Classes, structs, enums, type aliases | `CamelCase` | `Greeting`, `NameList` |
| Functions and methods | `snake_case` | `greet()`, `trim()` |
| Local variables, parameters, public data members | `snake_case` | `trimmed`, `first` |
| Private data members | trailing `_` | `names_` |
| Constants (`constexpr`, `static const`) | `k` + `CamelCase` | `kWhitespace` |
| Enumerators | `k` + `CamelCase` | `Mode::kStrict` |
| Macros | `UPPER_CASE` | `STRICT_NAMES` |
| Namespaces | the package's identifier | `lineextraction` |
| Template parameters | `CamelCase` | `Value` |
| GoogleTest suites and cases | `CamelCase` | `TEST(Greet, TrimsSurroundingWhitespace)` |
| Benchmarks | `BM_` + `CamelCase` | `BM_Greet` |

Test and benchmark names are generated class names, which is why they do not
follow the function rule.

## Global state and static initialization

| Rule | Caught by |
| --- | --- |
| No mutable global or namespace-scope variable; pass state explicitly | `cppcoreguidelines-avoid-non-const-global-variables` |
| A global whose constructor may throw is a crash before `main()` | `cert-err58-cpp` |
| A global that reads another translation unit's global may read it unconstructed | review |
| A function-local `static` constructed on first use is fine | -- |

`constexpr` globals, like the example's `kWhitespace`, have none of these
problems. No macro here builds a shared library, so a second copy of a
global per loaded library is not a hazard yet; it becomes one the moment a
`cc_shared_library` appears.

## Allowed with a reason

| Pattern | When | Require |
| --- | --- | --- |
| `reinterpret_cast` | Reading bytes as a type at a C or I/O boundary | A comment and a `NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast)` |
| `std::thread` | Task-based code (`std::async`, `std::jthread`) does not fit | A comment on its lifetime; `make sanitize-cpp SANITIZER=tsan` |
| A raw `const char*` | A C API's boundary | A comment naming the boundary |
| `using namespace` | Never, not even in a test | -- |

### NOLINT

**A suppression names its check, and its reason sits on the line above.**
A bare `// NOLINT` silences every check on the line, including ones that
matter, and says nothing to the next reader:

```cpp
// Google Benchmark's loop: `_` is the iteration, never read.
for (auto _ : state) {  // NOLINT(clang-analyzer-deadcode.DeadStores)
```

Prefer a fix to a suppression, and a narrower check to a wider one. A test
directory that needs an exemption for all its files says so in a
`.clang-tidy` of its own, which inherits the root one, with the reason as a
comment, the way the root file explains each check it switches off.

## Formatting

`.clang-format`, via `make format-check-cpp`; `make format-cpp` rewrites in
place.

| Rule | Value |
| --- | --- |
| Base style | Google |
| Line length | 120 (`.editorconfig` matches; `tools/quality/lint_contract_test.sh` holds them equal) |
| Indent | 2 spaces |
| Pointer and reference | `char* argv`, `const std::string& name` |
| Includes | own header, standard library, everything else |

The clang-format and clang-tidy that count are the ones `uv.lock` pins, LLVM
21.1.6: another version formats differently and reports other findings.
`make format-cpp`, `make format-check-cpp` and `make typecheck-cpp` run them
from the `.venv`, whatever LLVM the machine has installed.

## References

- [Rationale and alternatives for each rule](../../../.agents/skills/cpp-governance/references/rationale.md)
