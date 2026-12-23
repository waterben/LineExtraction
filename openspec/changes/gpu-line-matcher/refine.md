# Refine

## 2026-12-23 -- architecture

Baseline: `FilterState::run` in `libs/gpu/src/line_filter.cpp` holds the choice and the
fallback of a switched call; `pairs_on_device` in `pair_kernel.cu` starts one thread per
first line, twice; `sum_rows` in `lr_kernel.cu` leaves the last step of a descriptor to the
host; `choose_backend` knows one threshold per policy.

- The matchers need the same choice and fallback, so `FilterState` moves to a header both
  use. No boundary moves and no dependency is added.
- Compatibility: `Workload` gains a last member with a default, so an initialization by
  position keeps its meaning. Mode `auto` moves small calls of the filters to the CPU,
  which the proposal states.

## 2026-12-23 -- readiness

- Dry red: the threshold, the matchers' CPU path, the calibration and the binding fail
  without a device. The device cases skip here and are run on another machine by 5.1.
- Checks: `bazel test` and the CUDA 12.6 build run in this session.
- Grants: none (workflow standard).
- Dependencies: WP-004 needs the matchers' interface only, WP-005 needs both.
- Testing: tdd.

Verdict: ready: unattended
