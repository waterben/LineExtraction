# Review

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
