---
name: sanitizers
description: "Running the C++ suites under AddressSanitizer, UndefinedBehaviorSanitizer or ThreadSanitizer, and reading what they report. Use when: ASan, UBSan, TSan, address sanitizer, undefined behavior sanitizer, thread sanitizer, a memory leak, use-after-free, buffer overflow, signed overflow, a data race, make sanitize-cpp, checking a C++ change before pushing it, a sanitizer config in .bazelrc."
metadata:
  module: cpp
---

Follow the attached canonical sanitizers skill:

@../../../.agents/skills/sanitizers/SKILL.md
