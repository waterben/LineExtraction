---
name: bazel-patterns
description: "The Bazel macros, package layout, feature flags and module dependencies of the repository's C++ packages, and the C++ roots they live under. Use when: writing or editing a BUILD.bazel file, adding a C++ package, moving the C++ packages to another directory, tools/cpp/roots.txt, make cpp-roots, a library, binary, test or benchmark target, choosing between project_cc_library, project_cc_binary, project_cc_tests and project_cc_benchmarks, test target naming, visibility, strip_include_prefix, adding a feature flag or if_enabled, adding or patching a dependency in MODULE.bazel, refreshing MODULE.bazel.lock, why cc_library, cc_binary and cc_test are never loaded directly."
paths: ["**/BUILD.bazel", "**/*.bzl", "MODULE.bazel", "REPO.bazel", ".bazelrc"]
metadata:
  module: cpp
---

# Bazel patterns

Every C++ package here is built by Bazel, through the macros in
`tools/bazel/cc.bzl`, so a package's `BUILD.bazel` names what is particular
to it and nothing else. The macros' module docstring records why each one
behaves the way it does; read it before changing a macro. The commands that
build, test and analyze the result are the `make` verbs in `building` and
`execute-tests`.

## The package layout

A package sits anywhere under one of the C++ roots `tools/cpp/roots.txt`
lists, one directory per line -- `native/` in the template. The roots are
what the tooling treats as this repository's own C++: clang-tidy, the compile
database, the sanitizer and coverage runs, the coverage floors, the
benchmarks, the wheels and the API reference read them, so a vendored
library outside them is built but never analyzed, sanitized or measured. To
use other roots, edit that file, move the packages, and run `make
cpp-roots`, which rewrites the labeler's and the scoped CI's path lists;
`make cpp-roots-check` fails until it has.

The macros glob against this layout, so a package that follows it passes no
`srcs` or `hdrs`:

```text
<root>/<pkg>/
    BUILD.bazel
    include/<pkg>/*.hpp       public headers: #include "<pkg>/x.hpp"
    src/*.cpp, src/*.hpp      sources and private headers
    test/*_test.cpp           one GoogleTest target per file
    bench/*_benchmark.cpp     one Google Benchmark binary per file
    cli/main.cpp              a program's main(), named by its binary's srcs
```

`native/lineextraction/` is the worked example of every part of it. `init`
renames it, and its include directory, to the project's identifier.

## The macros

| Macro | Wraps | Makes |
| --- | --- | --- |
| `project_cc_library` | `cc_library` | A library from `src/**` and `include/**` |
| `project_cc_binary` | `cc_binary` | A program, from `src/**` unless `srcs` names its sources |
| `project_cc_tests` | `cc_test` | One test per `test/**/*_test.cpp` |
| `project_cc_benchmarks` | `cc_binary` | One benchmark binary per `bench/**/*_benchmark.cpp` |

```starlark
load("//tools/bazel:cc.bzl", "project_cc_benchmarks", "project_cc_binary", "project_cc_library", "project_cc_tests")

project_cc_library(
    name = "lineextraction",
    visibility = ["//visibility:public"],
)

project_cc_binary(
    name = "greet",
    srcs = ["cli/main.cpp"],
    deps = [":lineextraction"],
)

project_cc_tests(deps = [":lineextraction"])

project_cc_benchmarks(deps = [":lineextraction"])
```

What they do that the rules alone do not:

- **Glob the sources** from the layout above; `srcs` or `hdrs` passed
  explicitly override the glob.
- **Set `strip_include_prefix = "include"`** on a library whose headers were
  globbed, so a consumer includes `"<pkg>/greet.hpp"` by package path, never
  by a relative one.
- **Fail at analysis on an empty glob**, naming the package. An empty
  library is a typo or a moved directory, not a library.
- **Link `gtest_main` into every test**, unless the call passes
  `gtest = False` for a test that writes its own `main()`, and default each
  test's `size` to `"small"`, Bazel's one-minute timeout.
- **Tag every benchmark `benchmark`.** `make build-cpp` builds the
  benchmarks, so they cannot rot; only `make bench-cpp` runs them, optimized
  and one after another, because a timing is not a test result.

**A `main()` never lives under `src/`.** The library globs `src/**`, so a
`main()` there links into the library and into every test beside it, where
it collides with `gtest_main`. A program's entry point goes under `cli/`
and its binary names it in `srcs`, as `:greet` does.

## Test target names

`project_cc_tests` names each test after its file, extension dropped:
`test/greet_test.cpp` becomes `//native/lineextraction:test/greet_test`. A
failing `bazel test` therefore names a file, and one test runs on its own:

```bash
bazel test //native/lineextraction:test/greet_test
bazel test //native/lineextraction:test/greet_test --test_filter='Greet.*'
```

## Visibility is never defaulted

The macros set no `visibility`, so Bazel's default applies: the
`BUILD.bazel` file's own `package(default_visibility = ...)`, or private. A
macro that made every target public would erase package boundaries as fast as
they are drawn. Grant the narrowest visibility that works, and name who gets
it:

```starlark
project_cc_library(
    name = "<pkg>",
    visibility = ["//<root>/<consumer>:__pkg__"],
)
```

The example library is `//visibility:public` only because it is an example
for a project to build on.

## A rule with no macro

`config_setting`, `bool_flag`, `filegroup` and `exports_files` have nothing
to wrap and are used directly, next to a macro call when need be. The four
C++ rules are the ones a package never loads from `@rules_cc` itself:
`cpp-governance` carries that ban.

## Feature flags

An optional code path, or an optional system dependency, is a build-time
flag rather than an edit to a `BUILD.bazel` file. Each flag in
`tools/bazel/features/BUILD.bazel` is a `bool_flag` with a `config_setting`
beside it named `<flag>_enabled`; `if_enabled()` from
`tools/bazel/features/features.bzl` selects on it:

```starlark
load("//tools/bazel/features:features.bzl", "if_enabled")

project_cc_library(
    name = "lineextraction",
    defines = if_enabled("strict_names", ["STRICT_NAMES=1"]),
)
```

- **`defines`, not `local_defines`,** when the package's tests should see the
  flag and test the path it switches on.
- **Test both arms.** The example's test file has an `#if defined(...)`
  case for each, so whichever way it is built, the path is asserted.
- **A new flag adds both the `bool_flag` and its `config_setting`**, and
  joins the recipe of `make sanitize-cpp-asan`, the AddressSanitizer run
  with every flag on, which the lint contract holds to the flag list.
- A host that always wants one sets it in its gitignored `.user.bazelrc`:
  `build --//tools/bazel/features:strict_names=true`. Never in `.bazelrc`.

## Dependencies

`MODULE.bazel` takes every dependency from the Bazel Central Registry,
through the local registry `tools/bazel/registry/` first (see `.bazelrc`). A
dependency only the tests or the benchmarks use is a `dev_dependency`, as
`googletest` and `google_benchmark` are.

**A dependency change lands with its lock.** `MODULE.bazel.lock` is
committed, and CI runs with `--lockfile_mode=error`, so an edit to
`MODULE.bazel` without a refreshed lock fails there:

```bash
bazel mod deps --lockfile_mode=update   # refresh MODULE.bazel.lock
```

A dependency the central registry lacks, or one that needs a patch, goes into
the local registry under a version of its own; `tools/bazel/registry/README.md`
says how. `REPO.bazel` keeps Bazel out of the other stacks' installed trees
(`node_modules`, `.venv`); a new directory of that kind joins its list.

## Python bindings

A package's bindings are a Bazel package of their own beside it,
`<root>/<pkg>/python/`, built with the macros in `tools/bazel/pybind.bzl`:

```starlark
load("//tools/bazel:pybind.bzl", "project_pybind_module", "project_pybind_tests", "project_pybind_wheel")

project_pybind_module(
    name = "lineextraction_native",       # the Python import name
    deps = ["//native/lineextraction"],
)

project_pybind_tests(deps = [":lineextraction_native_py"])

project_pybind_wheel(
    name = "wheel",
    distribution = "lineextraction_native",
    modules = [":lineextraction_native"],
)
```

- **`project_pybind_module`** builds the extension from every `.cpp` in the
  package, writes `<name>.pyi` with pybind11-stubgen inside the build, and
  wraps both in `:<name>_py`. A stub is never written by hand or committed:
  it is regenerated from the compiled module on every build that needs it.
- **The extension's name is not the package's.** The Python stack's own
  package for the project takes that import name, so the example's
  extension is `<pkg>_native`.
- **`project_pybind_tests`** makes one `py_test` per `*_test.py`, each a
  `unittest` module. They run in `make test-cpp`, against Bazel's hermetic
  Python, not uv's environment.
- **Everything that loads the extension into Python carries the
  `no-sanitizers` tag**, which the `asan`, `ubsan` and `tsan` configurations
  filter out: an instrumented extension cannot load into an uninstrumented
  interpreter. The C++ it binds is tested under them by its own GoogleTest
  targets.
- **The interpreter is `.python-version`'s.** `MODULE.bazel` pins the same
  version for the toolchain and the pip hub, and `pybind.bzl`'s
  `PYTHON_TAG` tags the wheel with it; the lint contract holds all three
  together.
- **A Bazel Python target's dependency** goes in
  `tools/bazel/python/requirements.in`, then `make bindings-lock` rewrites
  the hashed lock it is read from; it is not a uv dependency.
- **The uv environment imports them too.** `make bindings-env` builds every
  extension and its stub, copies both into the gitignored `build/bindings/`,
  and names that directory in a `.pth` file in the `.venv`
  (`tools/bazel/python/bridge.py`). A package under `python/` then imports
  `<pkg>_native`, and mypy checks its calls against the stub. The bridge
  finds each extension by the `project_pybind_module` tag on its `_py`
  library, so a new package's bindings need nothing more. It copies rather
  than links: `bazel-bin` follows the last build's configuration, and after
  a sanitizer build it names an extension the `.venv`'s interpreter cannot
  load.

## Adding a package

1. Lay it out as above and write its `BUILD.bazel` with the macros.
2. **Give it a coverage floor**: a `<root>/<pkg> <percent>` line in
   `tools/cpp/coverage-floors.txt`. `make coverage-cpp` fails on a package
   with sources and no floor.
3. Run `make compile-commands` again, so clangd knows the new files.

## Checking a BUILD change

```bash
make lint-cpp           # buildifier's lint over every Bazel file
make format-check-cpp   # buildifier's formatting, and clang-format's
make build-cpp          # every target, benchmarks included
bazel query 'rdeps(//..., //<root>/<pkg>:<target>)'   # who depends on it
```

## Cross-references

- **What each `make` verb builds, and the compiler:** `building`
- **Running the tests these macros generate:** `execute-tests`
- **The ban on the rules themselves, and the C++ rules:** `cpp-governance`
- **A lockfile, analysis or fetch failure:** `troubleshooting`
