# Refine

## 2026-12-22 -- architecture

Baseline: `edge_stage.cpp` refuses a derivative above 27 145 for a suppression and above
32 767 for zero crossings, and a border below 1 or 2; `find_candidates` in
`crossing_kernel.cu` tests one pixel to the right; `direction_of_maximum` in
`nms_kernel.cu` multiplies in `int`.

- No boundary moves, no dependency is added, and no public signature changes. More images
  run on the device, with results equal to the CPU's.

## 2026-12-22 -- readiness

- Dry red: the reasons for the CPU can fail without a device, the results on a device
  only. The device run covers the commit before the fix as well.
- Checks: `bazel test` and the CUDA 12.6 build run in this session. No GPU here:
  task 1.3 runs on another machine.
- Grants: none (workflow standard).
- Testing: tdd.

Verdict: ready: unattended
