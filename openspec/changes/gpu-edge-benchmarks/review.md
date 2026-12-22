# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- 8e4b796..f931973 -- WP-001 to WP-003

No critical or high finding. Eleven `fix` findings, none needs a person; all are
fixed in fae03fb. 6000 random cases of the multi-threaded edge source equal the CPU's.

- `fix`, medium: the documents said that no detector reads the derivatives. `LsdHough`
  reads them and the direction through `LsdLd`. They say so now, and the backlog lists
  the unused results.
- `fix`, medium: the multi-threaded baseline merged its seeds and assembled the
  derivatives on one thread. The seeds are merged in parallel, the rest when read.
- `fix`, medium: a `Switched Cuda` row could hold the CPU's linking after a device
  failure. The benchmark's edge source keeps its warnings, and a warning drops the row.
- `fix`, medium: the CPU's search does not end on an image that `nms_border` covers.
  The calibration and `le_gpu` refuse such an image; the loops belong to `lib_edge`.
- `fix`, medium: a switched edge source read the calibration file when constructed, so
  a broken file stopped one with mode `cpu` too. It asks with its first image now.
  Checked by reading only: no file is read on a machine without a device.
- `fix`, low: two doc comments in the binding stood above the wrong function.
- `fix`, low: the task that drops a CPU time from a GPU row had no test. It has four.
- `fix`, low: the README's shares of edge pixels were those of the Sobel source only.
- `fix`, low: `docs/BAZEL.md` did not list the edge sources among the parts of `le_gpu`.
- `fix`, low: a test comment promised a check of the policy that the test does not make.
- `fix`, low: the baseline's direction used the border at the time of reading. It uses
  that of the last image.
