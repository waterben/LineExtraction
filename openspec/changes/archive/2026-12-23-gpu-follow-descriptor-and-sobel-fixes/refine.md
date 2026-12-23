# Refine

## 2026-12-23 -- architecture

Baseline: `is_pair` for `MotionLine` in `gpu/detail/line_pairs.hpp` compares directions
without a full turn and knows no distance; `find_candidates` in `crossing_kernel.cu` tests
each zero for a second zero only and keeps the step in `short`; `edge_stage.cpp` takes any
derivative whose response stays below 2^24, and `gradient.cpp` any of up to 31 taps.

- No boundary moves and no dependency is added. `MotionFilterSpec` gains one member with
  the CPU class's default.

## 2026-12-23 -- readiness

- Dry red: the line filter and the reasons for the CPU can fail without a device, the zero
  crossings on a device only. The device run covers the commit before the fix as well.
- Checks: `bazel test` and the CUDA 12.6 build run in this session. No GPU here: task 1.4
  runs on another machine.
- Grants: none (workflow standard).
- Testing: tdd.

Verdict: ready: unattended
