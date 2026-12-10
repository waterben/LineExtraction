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

A comment starts with `///` and is plain prose. Its first sentence is the
summary; the rest says what the declaration returns, what it throws and
anything a caller has to know. Markdown works, so code is in backticks.

```cpp
/// A greeting, built, tested and documented the way every package here is.
namespace lineextraction {

/// Returns a greeting for `name`, without its surrounding whitespace.
///
/// Throws std::invalid_argument when `name` is blank.
[[nodiscard]] std::string greet(std::string_view name);

}  // namespace lineextraction
```

No `@param`, `\brief` or other Doxygen command: a sentence naming the
argument says the same and reads as well in the header as in the reference.
`cpp-governance` states the rule with the rest of the header conventions.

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
- **A comment Doxygen cannot read** -- a malformed command, an unknown
  one, a code block left open. `WARN_AS_ERROR` turns every such warning
  into a failure.

A friend declaration needs no comment of its own; the function it names
does.

## Publishing it

The reference is built on every run and kept nowhere: `build/doxygen/` is
ignored and rebuilt from scratch each time. To publish it, upload
`build/doxygen/html` from a workflow on `main` -- to GitHub Pages, say --
once the project has somewhere it wants it.
