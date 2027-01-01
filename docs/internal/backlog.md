# Backlog

Open work that has no branch yet. An item becomes a change on the branch that
executes it and is ticked off (removed) in that same change.

## GPU descriptors and matching

Brute-force matching (`SwitchedMatcher` in `libs/gpu`), the LBD descriptor
(`SwitchedLbd`), the left-right descriptor of the stereo and motion matchers
(`SwitchedLrDescriptor`), their line filters (`SwitchedStereoLineFilter`,
`SwitchedMotionLineFilter`) and both matchers from end to end
(`SwitchedStereoLineMatcher`, `SwitchedMotionLineMatcher`) are done.

- **Descriptors that stay on the device** for `SwitchedMatcher`, which uploads what
  `LineStream` gives. On a GTX 1060 the two uploads of a match take 0.2 ms with 1000
  lines a side and 0.3 ms with 2500, which is 3 to 8 percent of the match. The host
  needs the descriptors either way, since it computes the distances of the matches.

## GPU line detector

The detector of [ADR 0111](../adr/0111-link-edge-pixels-in-parallel.md), from the
image to the segments on the device. It is `LsdChains` in `libs/gpu`.

- **Sobel kernels of 9 taps and more.** `LsdChains` refuses them, since the device
  can round their derivatives differently from the CPU.

## Documentation and results on the GPU

The library README, the specs and `evaluation/performance/README.md` cover the GPU
code. These gaps are left:

- **York Urban scores with the older annotation.** The scores of the GPU detector count
  only the lines along the three main directions of a scene, so they cannot be compared
  with the [detector scores](../results/detector-scores.md), which use the annotation of
  every line. Score the GPU detector again with that one.
- **Pages for the GPU in `docs/concepts` and `docs/results`.** The switch has its
  [concept](../concepts/gpu-backends.md) and its [speed](../results/gpu-speed.md) a
  report. The other measurements of `evaluation/performance/README.md`, and the ideas
  behind the single GPU stages, have no pages yet.
- **GTX 1060 figures measured against a slower CPU.** Its times, speedups and the
  thresholds taken from them were measured when OpenCV was built without its SIMD code
  and the release build without fast-math. The ZBook's were measured again.
- **A timing test fails in safe builds.** `test_surface_lets_other_threads_run` of
  `//libs/algorithm/python:test_le_algorithm` expects 5 ticks of a second thread during
  a call of 43 ms, and got 3 in 3 of 5 runs alone on the ZBook with `--config=safe`.

## Detectors

## Documentation and results

What the library does beyond the thesis is to stand in this repository, with what
was measured. [The start page](../README.md) says where a concept page and a report go,
and [Since the thesis](../since-the-thesis.md) lists what is new. These are the gaps
that are left, in the order to close them; each item is one change.

A report says what was compared, on which data and with which command, and shows the
values before and after. Figures come from data anyone can get.

### Defects found while measuring

- **Color edges add less than in the thesis.** The information gain of color over
  gray edges is 0.3 to 2.1 points lower. The code of the thesis release and of the first
  commit, from 2019, does not give the thesis' values, so it takes the images the thesis
  used, or older code, to tell why ([measured](../results/thesis-tables.md)).
## Line Analyzer migration

After the web Line Analyzer release, adapt both apps during the transition so the
web app can become the sole actively developed Line Analyzer.

1. **Share settings, examples, and help.** Keep the existing detector preset source.
   Give built-in tool, preprocessing, and display settings stable IDs and reuse their
   types, units, defaults, ranges, choices, and availability rules across Qt and web.
   Keep host-specific differences explicit. The help topics in `resources/help` are
   shared; generate their setting tables from the definitions, and add illustrations,
   verifying local images in Qt, the wheel, and an offline notebook. Keep shared
   resources independent of optional contrib and Qt plotting dependencies.
2. **Track effective differences and close the agreed gaps.** Generate a CI comparison
   of the controls Qt and web actually offer, including optional-feature conditions.
   Require a reason and disposition for each intentional difference, and fail on new
   differences or stale exceptions. Use the report to review defaults and identify
   migration gaps. Cover detection, tuning, optimization, and ground-truth inspection,
   and decide which dataset-picker, colormap, and tool options still need a web
   equivalent. Check actual behavior on synthetic fixtures before aligning defaults
   or retiring a control.
3. **Deprecate Qt after the migration is verified.** Document the web replacement or
   approved retirement for each required Qt workflow. Verify the agreed workflows
   before announcing deprecation in the release and project documentation. Direct
   new feature development to the web app. Decide on removing the legacy source and
   build target separately.

See the [Qt analyzer](../../apps/line_analyzer/README.md),
[web analyzer](../../python/lsfm_analyzer/README.md), and
[detector presets](../concepts/detector-presets.md).

## Other

- **Wrong matches in `reconstruct_lines_stereo`.** The stereo filter allows any
  positive disparity, and 15 % of the kept lines are still more than 5 % off in depth
  ([report](../results/reconstruction-benchmark.md#the-cross-check)). In a trial on the
  same scenes, asking the disparity of a match to agree with that of its neighbors gave
  90 % right lines instead of 85 %, and lost about 200 of 3,500 right ones.
- **The Line Analyzer spends seconds on dense results.** At 40,000 lines the
  detection takes 50 ms and a run about 8 s: removing the old lines from the
  plot takes over 4 s, and filling the table and the plot over 2 s. Not worth
  fixing: the application stays as a legacy app, beside the web version.
- **The two York Urban scripts write different photos into one folder.** The
  photos of `setup_york_urban.sh` differ from those of
  `setup_york_urban_lines.sh`, so the [detector scores](../results/detector-scores.md) come out only with
  the latter's.
- **`PairwiseLineMatcher` can keep matches with incompatible rotations.** Two
  candidates that differ by more than the 45 degrees allowed are both kept when a
  third one supports each of them, since the selection checks shared lines and
  sides only. Reject them there too, and measure the matches before and after.
- **`LsdLd` computes results that nobody asked for.** Its `detect` calls
  `imageData("canny_map")` of `LdHough`, which fills every image of the detector: the
  derivatives, the direction and the magnitude beside the binary edge map. `LsdHough`
  pays for them on every image, and with a `SwitchedEdgeSource` they are downloaded
  from the GPU. Read the binary map alone.
- **Python binding tests that run nothing.** `py-test-exit-check` reads literal
  `py_test` rules, not the `project_pybind_tests` macro, so a binding test
  without a `__main__` block passes under Bazel without running a case, as
  `libs/gpu/python/tests/test_le_gpu.py` did. Let the check read the macro too.
- **ETH3D depth is read up to three pixels off.** `DepthResampler` in
  `tools/scripts/convert_eth3d.py` stores the depth of whole blocks of 4x4 pixels
  and drops the rest, while `DepthView.lookup` in
  `python/lsfm/synthetic/depth_transfer.py` stretches the grid over the whole
  image. Where a side is no multiple of 4 the position is off, most at the right
  and lower edge. Give `DepthView` the size of a block, test both together with such an
  image, and run the ETH3D part of `line_graph_benchmark` again.
- **Update Rerun.** The Python and C++ SDKs are far behind: 0.47.0 was
  released on 2026-12-16. The releases in between change the API; 0.34 removed the
  Python `rerun.recording` module, for one
  ([migration guides](https://rerun.io/docs/reference/migration/migration-0-34)).
  Move both SDKs together: `pyproject.toml` with `uv.lock`,
  `tools/bazel/python/requirements.in` with its lock file, the `rerun_sdk` archive
  and its patch in `MODULE.bazel`, `docs/LICENSES.md` and the version in
  [the Rerun guide](../RERUN.md). CI does not build the C++ demo, so build and run
  `//examples/other:rerun_cpp_demo` by hand.
