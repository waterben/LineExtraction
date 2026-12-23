# Review

## 2026-12-23 -- openspec-verify -- f072230 -- no CRITICAL, no WARNING, no SUGGESTION

Mode `first`. Base: `cuda` at c12d5fd, with `main` at ab4f03b merged in. Recommended
for verify: opus; this turn runs claude-opus-5-6 and is the session that did the work.

1. Completeness: all 3 tasks are ticked, and no `Deferred:` line is left.
2. Correctness: every scenario of the delta has a case in `test_switched_edge_source`.
   On a GTX 1060 with CUDA 12.6 all 39 cases pass at f072230 on Linux and on Windows,
   none skipped. At 8afae1d, the tests before the fix, 14 of them fail on Linux.
3. The other GPU targets pass there too: 19 of 19 on Linux, 18 of 18 on Windows, where
   the Python test does not build.
4. Documents: the lister was run. `libs/gpu/README.md` is updated; the current spec
   is stale until the archive applies the delta; the ADR on the line chains is corrected
   on the branch that edits it.
5. Without a device: 118 of 118 tests pass with CUDA 12.6 and 129 of 129 without CUDA.
   gcc and clang build it.
6. One edit outside the planned files: the GPU's motion line filter, merged in from
   `cuda`, copied a neighbor of the first direction bin that `main` has corrected.
   `test_line_pairs` found it.

Left to CI: `make check`. Not run: the sanitizers and CUDA 13.

## 2026-12-22 -- WP-001 Give the CPU's new results on the device -- no CRITICAL, 1 WARNING, 4 SUGGESTION

Reviewer: an independent reviewer on opus (profile balanced), read-only.

- WARNING, fixed: the README's example added 1 to `magnitudeMax()`, which can be `INT_MAX`
  on the device now.
- SUGGESTION, fixed: a comment and the proposal said that both backends sum in `float`.
  One of the two does: the device for a derivative, OpenCV for a Laplacian.
- SUGGESTION, fixed: no case that runs without a device covered a border below 1, and
  none a negative one. `ABorderBelowOneIsNoReasonForTheCpu` does, and the device cases
  include -1.
- SUGGESTION, fixed: a threshold of 1.5 of the range left `int` for 7 and 9 taps. It is
  1.2 now.
- SUGGESTION, not changed here: three comments and documents on the line chains still
  give the overflow as the reason for their limit of 5 taps. They are edited on another
  branch, whose author gets the list.

Checked without a finding: direction, tie rule and magnitude against the CPU headers
for all 2^32 pairs of `short`; the kernels' bodies on the host against the CPU classes
over sizes, borders and options, 83,864 runs of the suppression and 223,326 of the zero
crossings, without a read outside the image; the limit 2^24 against `cv::sepFilter2D`.
