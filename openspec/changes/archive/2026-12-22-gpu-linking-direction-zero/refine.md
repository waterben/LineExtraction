# Refine

## 2026-12-22 -- architecture

Baseline: `link_edges` passes 1 as the smallest direction for the binary map and 0
for the other (`libs/gpu/src/linking_kernel.cu:132`); `lsfm::hysteresis_binary` marks
what `detail::hysteresis_map` follows, every direction above -1
(`libs/edge/include/edge/hysteresis.hpp`).

- No boundary moves, no dependency is added, and no public signature changes.

## 2026-12-22 -- readiness

- Dry red: 1.1 can fail on a device only. The device run covers the commit before
  the fix as well, so that the failure is seen.
- Checks: `bazel test` and the CUDA 12.6 build run in this session. No GPU here:
  task 1.3 runs on another machine.
- Grants: none (workflow standard).
- Testing: tdd.

Verdict: ready: unattended
