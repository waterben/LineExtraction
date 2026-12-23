# Review

## 2026-12-23 -- openspec-verify -- de59a8e -- 0 CRITICAL, 1 WARNING, 9 SUGGESTION

Mode `delta`: what changed since 9f975cc. Base: `origin/cuda` at c12d5fd, as the calling
session fetched it; the branch is not behind it. Recommended for verify: opus
(claude-opus-5-5, effort medium); this turn runs claude-opus-5-6. No Bazel command ran
in this pass.

The CRITICAL is settled: `README.md` names `le_edge` and the edge sources, and the Impact
list names `README.md`. Five of the six WARNINGs are settled: the list in `docs/BAZEL.md`,
the measured commit, the spread and its cause, the comparison of `LsdHoughP` and `LsdHough`
with all cores, and the outcome of task 2.1, which says that no test covers the rows.
The four SUGGESTIONs that asked for an edit are settled too.

- WARNING, `libs/gpu/python/tests/test_le_gpu.py:621`: the new device case of
  `calibrate_edges` has no recorded pass on a device. The outcome of task 3.1
  (`tasks.md:37`) cites the run at 9f975cc, which is older than the case; without a device
  it is skipped. The calling session is running it on the GTX 1060. Record the result there.
- SUGGESTION, `libs/gpu/python/tests/test_le_gpu.py:466`: `calibrate_frequency` is still
  tested only where it raises. The new case covers the shared `add_operations`, but not
  the operation names `calibrate_frequency` passes to it.
- SUGGESTION, `evaluation/performance/README.md:531`: that the runs of one image are close
  together cannot be read from the table at 0.15 MP, whose deviation is over five images,
  and at 4K `LsdEL` in mode `auto` has 141.5 ± 12.0 ms. Limit it to the `Cuda` rows at 4K.
- SUGGESTION, `tasks.md:25`: it names the two runs as evidence for how a failed linking
  drops a row. Neither run had one: without a device nothing links on the GPU, and on the
  GTX 1060 no row was left out. Say that this path was checked by reading only.
- SUGGESTION, `proposal.md:41`: the `Code:` list leaves out `apps/gpu_calibrate.cpp`, which
  task 1.1 now names.
- SUGGESTION, D-001 to D-005, five entries, are `defaulted`, as the pass below lists them;
  the log has not changed. Open to review with `openspec-walkthrough`.

Checked without a finding: all four tasks are ticked and none has a `Deferred:` line; the
new texts against the table, the calibration file and the code; the documents the lister
gives, with the proposal's terms. The merge also changed `lsd_ld.hpp`, but only `LsdLdES`,
which no row uses.

Run here: `openspec validate --strict`, `task-format-check`, `lint-spell`,
`proposals-check`, `agents-check` and ruff on the changed test pass; `decisions open` lists
nothing. Taken from the calling session: at 9f975cc the 20 GPU targets on a GTX 1060, on
Windows and Linux, and the two Python targets on Linux; at de59a8e, without a device,
`test_le_gpu`, `test_parallel_edges`, and the lint, format, docs, types and license
checks. Left to CI: clang-tidy and AddressSanitizer on the changed test, and `make check`.
Next: record the device case, then `openspec-archive`.

Settled after this pass: the device case ran on the GTX 1060, failed because the case
itself read the calibration by a C++ name, and passes at 90037e1; task 3.1 records it. The
README, `tasks.md:25` and `proposal.md:41` are corrected.

## 2026-12-23 -- openspec-verify -- 9f975cc -- 1 CRITICAL, 6 WARNING, 9 SUGGESTION

Mode `first`: no earlier pass. Base: `origin/cuda` at c12d5fd, as the calling session
fetched it; the branch is not behind it. The ticks and outcomes in `tasks.md` are
uncommitted and were read from disk. Recommended for verify: opus (claude-opus-5-5,
effort medium); this turn runs claude-opus-5-6. No Bazel command ran in this pass.

- CRITICAL, `README.md:266`: it says that `le_gpu` needs only `le_geometry`. The module
  now imports `le_edge` too (`libs/gpu/python/src/module_le_gpu.cpp:11`), which imports
  `le_imgproc`. The table at `README.md:200` does not name the edge sources either. The
  branch does not change this file, and the proposal's Impact list does not name it.
- WARNING, `docs/BAZEL.md:107`: the list of what `lsfm_gpu_calibrate` times leaves out
  the edge sources. The branch changed only line 670 of this file.
- WARNING, `evaluation/performance/README.md:541`: it says that only the GPU's linking
  changed after the measurement. The merge b51fd7b also changed the CPU's
  `hysteresis_binary` (`libs/edge/include/edge/hysteresis.hpp:112`), which both Hough
  detectors call. So all ten `LsdHoughP` and `LsdHough` rows, CPU ones included, are of
  code the branch no longer has. Say so and name the commit measured, or measure again.
- WARNING, `evaluation/performance/README.md:530`: "a small spread inside each" does not
  hold at 0.15 MP, where the GPU rows of `LsdEL` and `LsdEP` have a deviation of 16 to
  31 % of their mean, over five images. It holds at 4K. The last sentence of that item
  also draws a firm "therefore" from a cause the item calls only likely.
- WARNING, `evaluation/performance/README.md:524`: the spec asks per task for the size
  from which the GPU beats the CPU on all cores, or that none does. For `LsdHoughP` and
  `LsdHough` the text compares with one thread only. By the table neither wins reliably
  at any size: at 4K `LsdHoughP` is on a par, and `LsdHough` wins one run of two.
- WARNING, `specs/evaluation-gpu-benchmark/spec.md:12`: neither scenario of the
  end-to-end requirement has a test. `test_device_task` proves the rule that drops a
  time, but nothing tests the rows of `gpuLsd.cpp` or its `WatchedEdgeSource`, which
  turns a failed linking into a dropped time. The evidence is the run without a device in
  the outcome of task 2.1 and the README's table. Say there that no test covers them.
- WARNING, `libs/gpu/python/tests/test_le_gpu.py:610`: `calibrate_edges` is tested only
  where it raises, with a device too, so no test shows that it adds the timings the
  requirement asks for. The same holds for `calibrate_frequency`, whose code this branch
  moved into the shared `add_operations`. Add a device case or name the gap.
- SUGGESTION, `evaluation/performance/README.md:484`: the table shows the GPU ahead with
  the Laplacian at 153,600 pixels already, 2.09 against 2.20 ms. The crossover is 307,200
  because a win needs 5 % (`kGpuWinMargin`), which the text does not say.
- SUGGESTION, `libs/gpu/apps/gpu_calibrate.cpp:8`: the file comment lists what the
  command times without the edge sources.
- SUGGESTION, `evaluation/performance/tests/test_parallel_edges.cpp:89`: only `LsdEL`
  is compared on the parallel source. The other three follow from the equal maps and
  seeds, but `LsdHoughP` and `LsdHough` also link; one more detector would show it.
- SUGGESTION, `tasks.md:11`: `Change:` of task 1.1 names `test_switched_edge_source.cpp`,
  which the branch does not change. Drop it.
- SUGGESTION, D-001 is `defaulted`: a timed calibration pass reads the direction map, the
  seeds and the magnitude only. Open to review with `openspec-walkthrough`.
- SUGGESTION, D-002 is `defaulted`: the edge sources are calibrated on the noise image.
  Open to review with `openspec-walkthrough`.
- SUGGESTION, D-003 is `defaulted`: the multi-threaded baseline lives in the benchmark's
  support code. Open to review with `openspec-walkthrough`.
- SUGGESTION, D-004 is `defaulted`: Python gets the edge sources, not the line detectors
  on them. Open to review with `openspec-walkthrough`.
- SUGGESTION, D-005 is `defaulted`: the tests are written with the code. Open to review
  with `openspec-walkthrough`.

Checked without a finding: all four tasks are ticked and none has a `Deferred:` line;
every requirement is on a `Covers:` line; the MODIFIED requirements start from the text
the specs have now; the code against the proposal's Decisions, by reading; the
calibration table and crossovers against the JSON file; the other ratios of the new
section against its table; the other listed documents. The merge left no stale or
duplicated text in `libs/gpu/README.md`, `libs/gpu/python/README.md`, `calibrate.hpp` or
`gpu_binding.cpp`. The shares of the card's clock states are in no file of the
repository, so they could not be checked.

Run here: `openspec validate --strict`, `task-format-check` and `lint-spell` pass, and
`decisions open` lists nothing. Taken from the calling session, not rerun: the Bazel
tests without CUDA (34 pass, one incompatible target skipped), and the GPU tests on a
GTX 1060, Windows and Linux, at 8722658.

Still open before the archive: the GPU tests at 9f975cc, which the calling session is
repeating. The merge changed the linking kernel, `calibrate.cpp` and the binding after
8722658, so the recorded run does not cover them. Left to CI: clang-tidy and
AddressSanitizer on the merged sources, and `make check`. Next: `openspec-apply` for the
documents and tests, `openspec-update` for `tasks.md` and the Impact list.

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
