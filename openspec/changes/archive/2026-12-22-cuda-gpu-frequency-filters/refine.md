# Refine

## 2026-12-21 -- architecture

Baseline: the operators are header-only CPU classes
(`libs/imgproc/include/imgproc/quadratureLGF.hpp:326`, `pc_lgf.hpp:438`,
`pc_sqf.hpp:349`) with public static filter functions, and `libs/gpu` holds one
switched operator (`libs/gpu/include/gpu/gradient.hpp:76`) with its device side
behind a CUDA-free interface (`libs/gpu/src/device_gradient.hpp`).

- `calibrate.hpp` and the Python binding are shared with work on other
  operators. Decision: add to them without changing what exists, so a merge with
  another branch is a plain union.
- The new device side is its own source file and interface, not an extension of
  the gradient's, so neither constrains the other.

No compatibility promise is broken: nothing existing changes its behavior.

## 2026-12-21 -- readiness

- Dry red: the named test files are new or gain new cases.
- Checks: `bazel test`, `bazel build` with CUDA 12.6 and `doc-check-cpp` are
  available in this session. No GPU here: the two device cases skip.
- Grants: none (workflow standard).
- Testing: tdd.

Verdict: ready: unattended
