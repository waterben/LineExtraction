"""cppoptlib (CppNumericalSolvers) - header-only numerical optimizers on Eigen"""

load("@rules_cc//cc:defs.bzl", "cc_library")

package(default_visibility = ["//visibility:public"])

# The archive declares its headers in its own include/BUILD, without a
# dependency on Eigen; this target adds the repository's Eigen to them.
cc_library(
    name = "cppoptlib",
    deps = [
        "//include:cppoptlib",
        "@eigen",
    ],
)
