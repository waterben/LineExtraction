# Refine

## 2026-12-22 -- architecture

Baseline: `SwitchedPhaseCongruency` refuses -2 in `validated`
(`libs/gpu/src/frequency.cpp:79`); the device downloads the first amplitude for any
negative method (`libs/gpu/src/frequency_cuda.cpp:180`) and calls the host function
`noise_threshold` (`frequency.cpp:255`), so the method needs one branch there.

- No boundary moves and no dependency is added.
- A constructor that threw for -2 now accepts it. No caller can have relied on a
  working -2, so no compatibility promise breaks.

## 2026-12-22 -- readiness

- Dry red: -2 throws today, in C++ and in Python. Task 2.1 is green on arrival and
  names its perturbation.
- Checks: `bazel test` and the CUDA 12.6 build run in this session. No GPU here:
  task 2.3 runs on another machine.
- Grants: none (workflow standard).
- Testing: tdd.

Verdict: ready: unattended
