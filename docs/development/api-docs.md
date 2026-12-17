# The C++ API reference

The `doxygen` module builds a reference of every package's public C++ API
from the comments in its headers, and fails the build when a public
declaration has none. A missing comment is caught where it is cheap to add,
in the change that added the declaration.

```bash
make docs-cpp     # writes build/doxygen/html/index.html
```

`make build`, and so `make check` and CI's `gate`, runs it. Doxygen comes
from Ubuntu's archive with the rest of the C++ toolchain, in
`containers/packages/ubuntu-cpp.txt`, so the development image, a native
host and CI all run the same 1.9 release.

## What it reads

The reference is a package's public API, nothing else:

- the headers under each package's `include/<pkg>/`, below the C++ roots
  `tools/cpp/roots.txt` lists, which is what another package or a user of
  the library includes. Sources, tests, benchmarks, command-line front ends
  and bindings are left out by `EXCLUDE_PATTERNS` in the `Doxyfile`. The
  `Doxyfile` names the roots as `$(CPP_ROOTS)`, which `make docs-cpp` sets,
  so Doxygen run on its own reads nothing;
- public and protected declarations. Private members are not API;
- not a namespace named `detail`, the place for what a header has to show
  but nobody should call (`EXCLUDE_SYMBOLS`).

## How a comment is written

A comment starts with `///` and opens with `@brief` and a one-sentence
summary. The detail a caller needs follows as its own paragraph, after an
empty `///` line, and the Doxygen commands close it: `@tparam` for every
template parameter, `@param` for every parameter, `@return` for a value
returned, `@throws` for each exception thrown on purpose, and `@note` for
what a caller must not miss. Markdown works, so code is in backticks.

```cpp
/// @brief Edge detection, linking and thresholding.
namespace lsfm {

/// @brief Estimate a threshold from an image's gradient histogram.
///
/// The histogram's bins span the magnitude's range.
///
/// @param mag Gradient magnitude image.
/// @return The threshold, in the units of `mag`.
/// @throws std::invalid_argument when `mag` is empty.
[[nodiscard]] double estimateThreshold(const cv::Mat& mag);

}  // namespace lsfm
```

`cpp-governance` states the rule with the rest of the header conventions.
`make doc-check-cpp` holds every header under a package's `include/` and
`src/` to it: `tools/cpp/doc_comments.py` parses each header with clang,
with the include paths Bazel's compile actions use, and fails on a public
declaration without a comment, a comment that does not open with `@brief`,
a parameter without its `@param` or `@tparam`, and a function returning a
value without its `@return`. It needs a Bazel build of the C++ roots, so it
runs with `make typecheck-cpp` rather than with the linters.
`tools/cpp/doc-comments-baseline.txt` lists the findings the library's
headers had when the check arrived, one `<file>: <finding>` per line, and
works as the API reference's baseline below does: the list only shrinks,
and `uv run python -m tools.cpp.doc_comments --write-baseline` rewrites it.

`make doc-check-cpp` parses each header with the include paths and
definitions Bazel's own compile actions pass, read from a compile database
it builds first with `tools/cpp/compile_commands.py`, so a header that
includes a fetched dependency parses as it compiles. A header clang cannot
parse is a finding too. Because it builds first, it runs with the type
checks (`make typecheck`), not the linters.

A repository whose headers predate the check may accept their findings in a
`doc-comments-baseline.txt` beside `tools/cpp/doc_comments.py`, one `path:
message` line each, without line numbers: `uv run python -m
tools.cpp.doc_comments --write-baseline` writes it. The check then fails on
a finding the file does not list and on a listed one that is gone, so the
list only shrinks. Never add a line by hand; remove one when its comment is
fixed. Without the file, every finding fails.

Each package's namespace carries one comment, in any of its headers. It is
required, not decoration: without it Doxygen leaves everything in the
namespace out of the HTML.

## What fails the build

`make docs-cpp` runs `tools/cpp/api_docs.py`, which runs Doxygen and then
reads the XML Doxygen wrote beside the HTML. It fails on either of two
things, and names the file and line of each:

- **A declaration without a comment** -- a namespace, a class, struct or
  union, or a public or protected function, variable, type alias, enum or
  macro. Doxygen's own warning for this is switched off, because it stays
  silent about everything in a namespace that has no comment; the XML lists
  every declaration either way.
- **A comment Doxygen cannot read, or one that leaves a parameter out** --
  a malformed command, an unknown one, a code block left open, a function
  whose comment documents some of its parameters but not all
  (`WARN_NO_PARAMDOC`). `WARN_AS_ERROR` turns every such warning into a
  failure.

A friend declaration needs no comment of its own; the function it names
does.

## The baseline

The library's headers predate the check, so
`tools/cpp/api-docs-baseline.txt` lists the declarations it accepts without
a comment, one `<file>: <kind> <name>` per line. A line carries no line
number, so an edit above a declaration does not move it, and overloads of
one name share a line. The check fails on an undocumented declaration the
list does not name, and on a listed one that now has its comment, so the
list only shrinks: document a declaration, remove its line. Never add a
line by hand;

```bash
uv run python -m tools.cpp.api_docs --write-baseline
```

rewrites the list from the current headers, for the rare change that moves
or renames many declarations at once.

## Publishing it

The reference is built on every run and kept nowhere: `build/doxygen/` is
ignored and rebuilt from scratch each time. To publish it, upload
`build/doxygen/html` from a workflow on `main` -- to GitHub Pages, say --
once the project has somewhere it wants it.
