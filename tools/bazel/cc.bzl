"""The C++ macros every package under libs/ builds with.

A package sits under one of the C++ roots tools/cpp/roots.txt lists --
`libs/` in this repository. Each macro wraps a rules_cc rule with this
repository's package layout, so a BUILD.bazel file names what is particular
to its package and nothing else:

    libs/<package>/
        BUILD.bazel
        include/<package>/*.hpp     public headers: #include "<package>/x.hpp"
        src/*.cpp, src/*.hpp        sources and private headers
        tests/test_*.cpp            one GoogleTest target per file
        benchmarks/bench_*.cpp      one Google Benchmark binary per file
        python/                     the package's bindings (tools/bazel/pybind.bzl)

A package loads these rather than the rules themselves: the defaults live in
one file, and the cpp-governance skill says why each is what it is.

Deliberate choices:

- A library may be header-only, but a library with neither sources nor
  headers fails at analysis, naming the package: an empty glob is a typo or
  a moved directory, not a library.
- Headers are found through `includes = ["include"]`, so `#include
  "edge/x.hpp"` resolves in the package and in every dependent alike.
- A test is named after its file, `tests/test_value.cpp` becoming
  `:test_value`, and links `gtest_main` unless it passes `gtest = False`.
- A test or benchmark listed in `contrib` is tagged `contrib` and gets
  `contrib_deps`: it links code under a license other than MIT, and
  `--build_tag_filters=-contrib` leaves it out.
- Every target compiles with WARNINGS, the strict set, and with `-Werror`
  when `//tools/bazel:werror` is set; `.bazelrc` sets it for every build.
  The macros add them rather than a path pattern in .bazelrc, so they follow
  a package wherever it sits and never reach a dependency. A benchmark takes
  BASE_WARNINGS only, because Google Benchmark's own macros trip the strict
  set.
"""

load("@rules_cc//cc:defs.bzl", "cc_binary", "cc_library", "cc_test")

SRCS = ["src/**/*.cpp", "src/**/*.hpp", "src/**/*.h"]
HDRS = ["include/**/*.hpp", "include/**/*.h"]
TESTS = ["tests/**/test_*.cpp"]
BENCHMARKS = ["benchmarks/**/bench_*.cpp"]

# The warnings every library and test compiles with.
BASE_WARNINGS = [
    "-Wall",
    "-Wextra",
    "-Wpedantic",
    "-Wmissing-field-initializers",
    "-Woverloaded-virtual",
    "-Wdangling-else",
    "-Wformat-security",
    "-Wshadow",
    "-Wsign-promo",
    "-Wundef",
    "-Wno-write-strings",
    "-Wreorder",
    "-Wdelete-non-virtual-dtor",
    "-Wno-comment",
    "-Wnoexcept-type",
    "-Wnon-virtual-dtor",
]

# The strict checks a library and its tests add; dependencies' headers are
# system headers, so these reach only this repository's code.
STRICT_WARNINGS = [
    "-Wconversion",
    "-Wsign-conversion",
    "-Weffc++",
    "-Wzero-as-null-pointer-constant",
    "-Wold-style-cast",
]

WARNINGS = BASE_WARNINGS + STRICT_WARNINGS

# The warnings under MSVC, which reads none of the GCC and Clang flags above:
# level 3, standard conformance, and the switches MSVC needs to accept this
# code -- __cplusplus set to the real standard, UTF-8 sources, and objects past
# the default section limit.
MSVC_WARNINGS = [
    "/W3",
    "/permissive-",
    "/Zc:__cplusplus",
    "/utf-8",
    "/bigobj",
]

def _msvc_copts(copts):
    """A target's own copts without the GCC and Clang warning flags MSVC rejects."""
    if type(copts) != type([]):
        return copts
    return [copt for copt in copts if not copt.startswith("-W")]

def warning_copts(copts = [], warnings = WARNINGS):
    """The warnings, a target's own copts, then -Werror where //tools/bazel:werror is set.

    A target's own copts still come after the warnings, so a `-Wno-` relaxes
    one even under -Werror. Under MSVC the warnings are MSVC_WARNINGS, without /WX for now, and a
    target's own `-W` flags are dropped, since MSVC reads none of them.

    Args:
        copts: the target's own copts, which come after the warnings and so can relax one.
        warnings: the warning set; WARNINGS unless a caller names another.

    Returns:
        The copts list to compile with.
    """
    return select({
        Label("@platforms//os:windows"): MSVC_WARNINGS + _msvc_copts(copts),
        "//conditions:default": warnings + copts,
    }) + select({
        Label("//tools/bazel:werror_posix"): ["-Werror"],
        "//conditions:default": [],
    })

def project_cc_library(name, **kwargs):
    """A cc_library from src/ and include/, its headers included by package path.

    Args:
        name: the target's name.
        **kwargs: any other cc_library argument; srcs and hdrs override the globs.
    """
    if kwargs.get("srcs") == None:
        kwargs["srcs"] = native.glob(SRCS, allow_empty = True)
    if kwargs.get("hdrs") == None:
        kwargs["hdrs"] = native.glob(HDRS, allow_empty = True)
    if not kwargs["srcs"] and not kwargs["hdrs"]:
        fail("project_cc_library in //%s found no sources or headers (%s)" % (
            native.package_name(),
            ", ".join(SRCS + HDRS),
        ))
    kwargs.setdefault("includes", ["include"])
    kwargs["copts"] = warning_copts(kwargs.get("copts", []))
    cc_library(name = name, **kwargs)

def project_cc_binary(name, **kwargs):
    """A cc_binary, from src/ unless srcs names its sources.

    Args:
        name: the target's name.
        **kwargs: any other cc_binary argument.
    """
    if kwargs.get("srcs") == None:
        kwargs["srcs"] = native.glob(SRCS, allow_empty = True)
    if not kwargs["srcs"]:
        fail("project_cc_binary in //%s found no sources (%s)" % (native.package_name(), ", ".join(SRCS)))
    kwargs["copts"] = warning_copts(kwargs.get("copts", []))
    cc_binary(name = name, **kwargs)

def _name(src):
    return src.split("/")[-1].removesuffix(".cpp")

def project_cc_tests(deps = [], srcs = None, gtest = True, contrib = [], contrib_deps = [], **kwargs):
    """One cc_test per tests/**/test_*.cpp, named after its file.

    tests/test_value.cpp becomes :test_value, so a failure names the file it
    is in.

    Args:
        deps: dependencies of every test, typically the package's library.
        srcs: the test files, instead of the glob.
        gtest: link GoogleTest's main(); False for a test that defines its own.
        contrib: the test files that link non-MIT code; each is tagged
            `contrib` and gets contrib_deps.
        contrib_deps: the extra dependencies of a contrib test.
        **kwargs: any other cc_test argument, given to every test; `size`
            defaults to "small", Bazel's one-minute timeout.
    """
    files = srcs if srcs != None else native.glob(TESTS, allow_empty = True)
    if not files:
        fail("project_cc_tests in //%s found no tests (%s)" % (native.package_name(), ", ".join(TESTS)))
    runner = ["@googletest//:gtest", "@googletest//:gtest_main"] if gtest else ["@googletest//:gtest"]
    size = kwargs.pop("size", "small")
    tags = kwargs.pop("tags", [])
    copts = warning_copts(kwargs.pop("copts", []))
    for src in files:
        is_contrib = src in contrib
        cc_test(
            name = _name(src),
            srcs = [src],
            deps = deps + runner + (contrib_deps if is_contrib else []),
            size = size,
            copts = copts,
            tags = tags + (["contrib"] if is_contrib else []),
            **kwargs
        )

def project_cc_benchmarks(deps = [], srcs = None, contrib = [], contrib_deps = [], **kwargs):
    """One Google Benchmark binary per benchmarks/**/bench_*.cpp.

    `bazel build //...` builds them, so they cannot rot; nothing runs them
    but `make bench-cpp`, because a timing is not a test result. Each is
    tagged `benchmark`, which is how that target finds them.

    Args:
        deps: dependencies of every benchmark, typically the package's library.
        srcs: the benchmark files, instead of the glob.
        contrib: the benchmark files that link non-MIT code.
        contrib_deps: the extra dependencies of a contrib benchmark.
        **kwargs: any other cc_binary argument, given to every benchmark.
    """
    files = srcs if srcs != None else native.glob(BENCHMARKS, allow_empty = True)
    if not files:
        fail("project_cc_benchmarks in //%s found no benchmarks (%s)" % (native.package_name(), ", ".join(BENCHMARKS)))
    tags = kwargs.pop("tags", [])

    # benchmark::DoNotOptimize is deprecated for some argument types.
    copts = warning_copts(["-Wno-deprecated-declarations"] + kwargs.pop("copts", []), BASE_WARNINGS)
    for src in files:
        is_contrib = src in contrib
        cc_binary(
            name = _name(src),
            srcs = [src],
            deps = deps + ["@google_benchmark//:benchmark_main"] + (contrib_deps if is_contrib else []),
            tags = tags + ["benchmark"] + (["contrib"] if is_contrib else []),
            copts = copts,
            **kwargs
        )
