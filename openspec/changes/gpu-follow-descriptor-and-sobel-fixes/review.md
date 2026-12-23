# Review

## 2026-12-23 -- WP-001 Follow the CPU classes in the GPU code -- no CRITICAL, 1 WARNING, 7 SUGGESTION

Reviewer: an independent reviewer on opus (profile balanced), read-only.

- WARNING, fixed: `SwitchedGradient` had no limit at 2^24, above which a sum in `float`
  is not exact. It uses the rule of the edge source now, `reason_to_derive_on_cpu`.
- SUGGESTION, fixed: recorded measurements that predate the change were not marked as
  such. `evaluation/performance/README.md` says so.
- SUGGESTION, fixed: comments and documents on the line chains still said that a Sobel
  of 7 taps overflows `short`.
- SUGGESTION, fixed: the grid on which a response counts as exact had a loose tolerance.
- SUGGESTION, fixed: a kernel of whole weights stored as `float` was refused.
- SUGGESTION, fixed: no case failed without the fix for the test of a pair in
  `line_pairs.hpp`.
- SUGGESTION, fixed: no case showed that a Sobel of 7 taps still runs on the device.
- SUGGESTION, fixed: the comments of the ranges in `derivative.hpp` described the
  unscaled kernels.

Checked without a finding: the rules of the device code against the CPU classes.
