# Refine

No person was available: each finding was decided by the most conservative
option, and the judgments about the product are `open` in `decisions.md`.

## 2026-12-27 -- architecture

Baseline: the mean the optimizer maximizes is private to
`PrecisionOptimize` (`libs/algorithm/include/algorithm/precision_optimize.hpp`,
`get_mean_func`); the profile is computed in the geometry binding
(`libs/geometry/python/src/geometry_binding.cpp`, `sample_profile`), linear
only; the page asks for it at fixed offsets
(`python/lsfm_analyzer/web/viewer.ts`, `OFFSETS`); no library computes
arrows, the application does in Qt (`quiverpanel.cpp`).

- A surface computed outside `PrecisionOptimize` would repeat its choice of
  mean. Decided: a method of the class, task 1.1.
- The gradient and optimizer bindings hold the interpreter lock, so one
  connection's long call stops the others. Decided: release it in 1.1 and 1.2.
  As for detection, one object is then not to be used from two threads.
- A large surface of a long line is slow: 10,201 profile samples of a 1,590
  pixel line took 0.9 s here. Decided: the grid's rows run in parallel, and
  only a shown surface is asked for, one request at a time.
- `line_samples` sits in the binding beside `line_profile`, not in a C++
  header. Kept: the precedent, and no C++ caller.
- `web/viewer.ts` grows further. Not split: the server and the widget serve
  one compiled file, and splitting needs a build step this change does not add.
- Compatibility: `line_profile` and the `profile` request only gain optional
  values with today's defaults.

## 2026-12-27 -- readiness

- Dry red: new tests only. The existing test files of the touched packages
  pass (`bazel test //libs/algorithm/... //libs/imgproc/python/...
  //libs/geometry/python/... //python/lsfm_analyzer:all`, 19 of 19, cached).
- Checks: `tools/dev/check-available.sh` reports the `Validate:` commands
  available.
- No toolchain, dependency or recorded-contract change; `static/viewer.js` is
  generated from `web/viewer.ts`.
- Grants: none (`workflow standard`). Testing: `tdd`.
- Dependencies: the work packages are serial; none is reported disjoint.
- Unknowns: probed with the built bindings that the Sobel gradient gives
  `int16` gx and `float32` magnitude. No spike needed.

Verdict: ready: unattended
