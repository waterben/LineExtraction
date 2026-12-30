# line_matching_eval against the library as it was before the pairwise matcher
# was written new, when it solved its adjacency matrix with ARPACK and SuperLU.
# Linking needs the system's ARPACK, LAPACK and BLAS (libarpack2-dev,
# liblapack-dev and libblas-dev on Ubuntu). docs/results/line-matching.md gives
# the command that puts this file into the worktree of such a commit.
load("@rules_cc//cc:defs.bzl", "cc_binary")
load("//tools/bazel:copts.bzl", "LE_COPTS_COMPAT")

cc_binary(
    name = "line_matching_eval",
    srcs = [
        "src/bsds500.hpp",
        "src/line_matching_eval.cpp",
    ],
    copts = LE_COPTS_COMPAT,
    data = ["@bsds500//:val"],
    deps = [
        "//libs/geometry:lib_geometry",
        "//libs/lfd:lib_lfd",
        "//libs/lsd:lib_lsd",
        "@bazel_tools//tools/cpp/runfiles",
        "@opencv",
        "@superlu",
    ],
)
