"""Compiler options for the C++ code outside the C++ roots."""

load("//tools/bazel:cc.bzl", "BASE_WARNINGS", "MSVC_WARNINGS", "WARNINGS")

# A package under libs/ takes its warnings from the project_cc_* macros in
# cc.bzl. These sets are for the code outside the C++ roots -- examples,
# apps, evaluation and third-party -- which builds with the rules directly.

def posix_copts(copts, msvc = []):
    """GCC and Clang flags, replaced by `msvc` under MSVC, which rejects them.

    The result is a select, so it can be added to a list but not nested in
    another select's value.

    Args:
        copts: the GCC and Clang flags.
        msvc: what to pass under MSVC instead; nothing unless a caller names it.

    Returns:
        The copts to compile with.
    """
    return select({
        Label("@platforms//os:windows"): msvc,
        "//conditions:default": copts,
    })

_BASE = BASE_WARNINGS

LE_COPTS_BASE = posix_copts(_BASE, MSVC_WARNINGS)

# The strict set with -Werror, for code held to the libraries' standard.
LE_COPTS = posix_copts(WARNINGS + ["-Werror"], MSVC_WARNINGS)

# Relaxed warnings for examples and legacy code
# Base warnings without strict conversion checks
LE_COPTS_COMPAT = posix_copts(_BASE + ["-Werror"], MSVC_WARNINGS)

# Warning flags for third-party C++ code (qplot, qplot3d). These two and
# ARPACKPP_COPTS stay plain lists: they are used inside another select's
# value, where a select cannot nest, and only on Linux.
LE_THIRD_PARTY_COPTS = [
    "-Wall",
    "-Wextra",
    "-Werror",
    "-Wno-effc++",
    "-Wno-conversion",
    "-Wno-sign-conversion",
    "-Wno-float-conversion",
    "-Wno-unused-parameter",
    "-Wno-deprecated-declarations",
    "-Wno-old-style-cast",
    "-Wno-zero-as-null-pointer-constant",
]

# Warning flags for third-party C code (gl2ps.c in qplot3d)
LE_THIRD_PARTY_C_COPTS = [
    "-Wall",
    "-Wextra",
    "-Werror",
    "-Wno-conversion",
    "-Wno-sign-conversion",
    "-Wno-unused-parameter",
    "-Wno-implicit-fallthrough",
    "-Wno-maybe-uninitialized",
]

# Warning flags for benchmarks (Google Benchmark uses deprecated patterns)
LE_BENCHMARK_COPTS = posix_copts(_BASE + [
    "-Werror",
    "-Wno-deprecated-declarations",  # benchmark::DoNotOptimize deprecation
], MSVC_WARNINGS)

# Warning flags for pybind11 binding code
# Relaxed warnings because pybind11 macros generate code that triggers
# -Weffc++, -Wold-style-cast, -Wconversion, etc.
LE_PYBIND_COPTS = posix_copts(_BASE + [
    "-Werror",
    "-Wno-effc++",
    "-Wno-old-style-cast",
    "-Wno-conversion",
    "-Wno-sign-conversion",
    "-Wno-zero-as-null-pointer-constant",
    "-Wno-unused-parameter",
], MSVC_WARNINGS)

# Warning suppressions for arpack++ headers (legacy C++98 code)
# arpack++ is not a system include, so we need to suppress warnings manually
ARPACKPP_COPTS = [
    "-Wno-shadow",
    "-Wno-overloaded-virtual",
    "-Wno-implicit-fallthrough",
    "-Wno-conversion",
    "-Wno-sign-conversion",
    "-Wno-old-style-cast",
    "-Wno-zero-as-null-pointer-constant",
    "-Wno-effc++",
]
