"""cppoptlib (CppNumericalSolvers) - header-only numerical optimizers on Eigen"""

load("@rules_cc//cc:defs.bzl", "cc_library")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "cppoptlib",
    hdrs = glob(["include/cppoptlib/**/*.h"]),
    includes = ["include"],
    deps = ["@eigen"],
)
