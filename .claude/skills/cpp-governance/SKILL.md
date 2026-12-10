---
name: cpp-governance
description: "C++ coding rules for the repository's C++ packages, under the C++ roots in tools/cpp/roots.txt: banned APIs, required patterns, naming, headers and includes, warnings and clang-tidy, NOLINT. Use when: writing C++ code, reviewing C++ code, checking banned APIs, raw new or delete, malloc, C-style casts, reinterpret_cast, using namespace, macros, globals and static initialization, include rules, naming conventions, exceptions, threads, a clang-tidy finding, a compiler warning, a NOLINT comment."
paths: ["**/*.cpp", "**/*.hpp", "**/*.cc", "**/*.h"]
metadata:
  module: cpp
---

Follow the attached canonical cpp governance skill:

@../../../.agents/skills/cpp-governance/SKILL.md
