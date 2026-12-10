---
name: bazel-patterns
description: "The Bazel macros, package layout, feature flags and module dependencies of the repository's C++ packages, and the C++ roots they live under. Use when: writing or editing a BUILD.bazel file, adding a C++ package, moving the C++ packages to another directory, tools/cpp/roots.txt, make cpp-roots, a library, binary, test or benchmark target, choosing between project_cc_library, project_cc_binary, project_cc_tests and project_cc_benchmarks, test target naming, visibility, strip_include_prefix, adding a feature flag or if_enabled, adding or patching a dependency in MODULE.bazel, refreshing MODULE.bazel.lock, why cc_library, cc_binary and cc_test are never loaded directly."
paths: ["**/BUILD.bazel", "**/*.bzl", "MODULE.bazel", "REPO.bazel", ".bazelrc"]
metadata:
  module: cpp
---

Follow the attached canonical bazel patterns skill:

@../../../.agents/skills/bazel-patterns/SKILL.md
