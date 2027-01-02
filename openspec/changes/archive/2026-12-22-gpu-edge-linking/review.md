# Review

## 2026-12-22 -- openspec-verify -- b9abdfe -- no CRITICAL, 1 WARNING, 7 SUGGESTION

Mode `first`: no earlier pass. Base: `origin/cuda` at 5cab381, fetched; the branch
is not behind it. The ticks and outcomes in `tasks.md` are uncommitted and were
read from disk. Recommended for verify: opus (claude-opus-5-5, effort medium);
this turn runs claude-opus-5-6. No Bazel command ran in this pass.

- WARNING, `specs/gpu-edge-source/spec.md:42` and
  `libs/gpu/src/edge_stage.cpp:93`: the requirement says what happens when the
  device fails in one of the four functions and that the warner reports it once,
  but no test makes it fail there; its only scenario is a changed policy. Task 1.2
  says that this branch is checked by reading only. Add a scenario and a case with
  a `DeviceEdges` that throws, or name the gap in the pull request's body.
- SUGGESTION, `libs/gpu/tests/test_switched_edge_source.cpp:292`: the scenario
  says that the map contains the whole winding edge; the case asks for more than
  1000 of its 3723 pixels, so on the CPU a break halfway would pass. Compare
  `linked(winding)` with `edges.directionMap()(winding)`; the CPU source links all
  3723 today, checked with the `le_edge` binding.
- SUGGESTION, `specs/gpu-edge-source/spec.md:32`: it names more than 4096 bins as
  the only histogram the CPU counts. `edge_stage.cpp:195` also leaves a scale that
  is not positive and finite to the CPU. Add that exception to the requirement.
- SUGGESTION, `libs/edge/python/src/edge_binding.cpp:96`: `PyEdgeSourceI` overrides
  every virtual function but the two this change makes virtual, so C++ code does
  not see a Python subclass's `hysteresis`. Add `PYBIND11_OVERRIDE` for both, or a
  backlog item.
- SUGGESTION, `libs/edge/python/README.md:64`, older than this change: it gives the
  values of `hysteresis_binary()` as 0/255; they are 0 and 1. Correct the comment.
- SUGGESTION, D-001 is `defaulted`: `threshold` takes a `ThresholdOtsu`, and no
  option thresholds with Otsu inside `process`. Open to review with
  `openspec-walkthrough`.
- SUGGESTION, D-002 is `defaulted`: `hysteresis_binary` keeps ignoring edge pixels
  of direction 0 that are not seeds. Open to review with `openspec-walkthrough`.
- SUGGESTION, D-003 is `defaulted`: the tests are written with the code. Open to
  review with `openspec-walkthrough`.

Checked without a finding: all three tasks are ticked; every requirement is on a
`Covers:` line; the kernels against `edge/hysteresis.hpp` and `ThresholdOtsu`, by
reading; the code against the proposal's Decisions; the listed documents, of which
no unchanged one describes the old behavior.

Run here: `openspec validate --strict` and `task-format-check` pass, and
`decisions open` lists nothing. Taken from the calling session, not rerun: the
Bazel tests without CUDA (30 of 30) and with CUDA 12.6 without a device (12 of 12),
docs, format and spelling checks. `license-check` and `//libs/eval/...` ran at
3a82be2, and nothing they read has changed since.

Still open before the archive: the run on a GTX 1060, Windows and Linux, at
b9abdfe. It is the only proof of the equality on a device and of the scenario
"Results after the policy dropped the device"; its result replaces `DEVICE_RUN` in
task 2.1. `core-build` was running during this pass. Left to CI: clang-tidy on
`edge_stage_cuda.cpp` and `test_switched_edge_source.cpp`, which changed after the
recorded run at 3a82be2, and `make check`, for which there is no cause here.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 8f5c241..3a82be2 -- WP-001 and WP-002

No defect in the product code; seven `fix` findings, none needs a person. Six are
fixed, one is recorded.

- `fix`, medium: a scenario said that both hysteresis maps contain a whole winding
  edge. The binary map stops at direction 0. The spec says so now.
- `fix`, low-medium: a device that fails after `process` was hidden behind the CPU
  in the device cases. Each case now has a warner of its own and expects it silent.
- `fix`, low: 4096 bins, the most the device takes, were never compared.
- `fix`, low: header and README did not say that `threshold` and `magnitudeMax`
  throw where the magnitude cannot be downloaded either.
- `fix`, low: the README's estimator gave the maximum no bin, and a flat image no
  finite scale. It uses the maximum plus 1.
- `fix`, low: linking adds the linked map to the device memory; the proposal said
  nothing is added. The two maps share one buffer now.
- `fix`, low, recorded: no test makes a device fail between `process` and one of
  the four functions. That branch of `EdgeStage` is checked by reading only.
