# The line optimizer measured while it used dlib. docs/results/line-optimizer.md
# gives the command that puts this file into the worktree of such a commit.
load("@rules_cc//cc:defs.bzl", "cc_binary")
load("//tools/bazel:copts.bzl", "LE_COPTS_COMPAT")

cc_binary(
    name = "line_optimizer_eval",
    srcs = [
        "old/line_optimizer_dlib.cpp",
        "src/line_optimizer_scene.hpp",
    ],
    copts = LE_COPTS_COMPAT + ["-Ievaluation/changes/src"],
    deps = [
        "//libs/geometry:lib_geometry",
        "//libs/imgproc:lib_imgproc",
        "@opencv//:core",
    ],
)
