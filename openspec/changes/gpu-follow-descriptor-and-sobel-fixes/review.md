# Review

## 2026-12-23 -- openspec-verify -- f319d65 -- no CRITICAL, no WARNING, no SUGGESTION

Mode `first`. Base: `cuda` at 8bab20b, with `main` at 97eb9d9 merged in. Recommended
for verify: opus; this turn runs claude-opus-5-6 and is the session that did the work.

1. Completeness: all 4 tasks are ticked, and no `Deferred:` line is left.
2. Correctness: every scenario of the three deltas has a case in the tests its task
   names. On a GTX 1060 with CUDA 12.6 all cases of `test_switched_edge_source` (41),
   `test_switched_gradient` (16), `test_switched_line_filter` (21) and
   `test_switched_lr_descriptor` (22) pass at f319d65 on Linux and on Windows, none
   skipped. At a79341d, the tests before the fix, 10 cases of `test_switched_edge_source`
   fail on Linux; the other tests do not compile there without the new member.
3. All GPU targets pass there: 21 of 21 on Linux, 20 of 20 on Windows, where the Python
   test was not run.
4. The deltas were compared with the specs that `cuda` got since they were written:
   archiving them removes no scenario.
5. Documents: the lister was run. `libs/gpu/README.md`, `libs/gpu/python/README.md`,
   `evaluation/performance/README.md`, the ADR on the line chains and the backlog are
   updated.
6. Without a device: 139 tests pass and 1 is skipped without CUDA, and 128 of 128 pass
   with CUDA 12.6. gcc and clang build it.
7. Edits outside the planned files: two accesses to an optional value in
   `libs/gpu/src/backend.cpp` and `libs/gpu/include/gpu/edge_source.hpp`, which
   clang-tidy reports since it checks the library headers. Their behavior is the same.

Left to CI: `make check`. Not run: the sanitizers and CUDA 13.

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
