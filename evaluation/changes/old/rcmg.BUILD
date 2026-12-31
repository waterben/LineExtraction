# rcmg_eval against the library as it was before the color morphological
# gradient was written new, when RCMGradient belonged to the contrib part.
# docs/results/color-morphological-gradient.md gives the command that puts this
# file into the worktree of such a commit.
load("@rules_cc//cc:defs.bzl", "cc_binary")
load("//tools/bazel:copts.bzl", "LE_COPTS_COMPAT")

cc_binary(
    name = "rcmg_eval",
    srcs = [
        "src/bsds500.hpp",
        "src/rcmg_eval.cpp",
    ],
    copts = LE_COPTS_COMPAT,
    data = ["@bsds500//:val"],
    tags = ["contrib"],
    deps = [
        "//libs/imgproc:lib_imgproc_contrib",
        "@bazel_tools//tools/cpp/runfiles",
        "@opencv",
    ],
)
