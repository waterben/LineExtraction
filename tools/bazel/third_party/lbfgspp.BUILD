"""LBFGS++ - header-only L-BFGS and L-BFGS-B solvers on Eigen"""

load("@rules_cc//cc:defs.bzl", "cc_library")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "lbfgspp",
    hdrs = glob([
        "include/LBFGS.h",
        "include/LBFGSB.h",
        "include/LBFGSpp/*.h",
    ]),
    includes = ["include"],
    deps = ["@eigen"],
)
