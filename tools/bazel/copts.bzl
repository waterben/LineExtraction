"""Compiler options for the C++ code outside the C++ roots."""

load("//tools/bazel:cc.bzl", "BASE_WARNINGS", "WARNINGS")

# A package under libs/ takes its warnings from the project_cc_* macros in
# cc.bzl. These sets are for the code outside the C++ roots -- examples,
# apps, evaluation and third-party -- which builds with the rules directly.

LE_COPTS_BASE = BASE_WARNINGS

# The strict set with -Werror, for code held to the libraries' standard.
LE_COPTS = WARNINGS + ["-Werror"]

# Relaxed warnings for examples and legacy code
# Base warnings without strict conversion checks
LE_COPTS_COMPAT = LE_COPTS_BASE + ["-Werror"]

# Warning flags for third-party C++ code (qplot, qplot3d)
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
LE_BENCHMARK_COPTS = LE_COPTS_BASE + [
    "-Werror",
    "-Wno-deprecated-declarations",  # benchmark::DoNotOptimize deprecation
]

# Warning flags for pybind11 binding code
# Relaxed warnings because pybind11 macros generate code that triggers
# -Weffc++, -Wold-style-cast, -Wconversion, etc.
LE_PYBIND_COPTS = LE_COPTS_BASE + [
    "-Werror",
    "-Wno-effc++",
    "-Wno-old-style-cast",
    "-Wno-conversion",
    "-Wno-sign-conversion",
    "-Wno-zero-as-null-pointer-constant",
    "-Wno-unused-parameter",
]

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
