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
- **Pages for the GPU in `docs/concepts` and `docs/results`.** These two folders hold a
  page per idea and a report per question. Split the measurements of
  `evaluation/performance/README.md` into reports there, one per topic.
- **GPU figures measured against a slower CPU.** The times, speedups and default
  thresholds of `auto` were measured when OpenCV was built without its SIMD code and the
  release build without fast-math. Measure them again on a GPU, and run `test_cuda` and
  the `//libs/gpu` tests with `--config=release`.
- **Exact CPU comparisons fail under `--config=release`.** Its fast-math reorders sums,
  so `//libs/gpu:test_line_pairs`, `//libs/gpu:test_lsd_chains`,
  `//libs/gpu/python:test_le_gpu` and `//libs/lfd:test_grad_img_rows` fail, while all
  four pass with `-O3` alone. `test_line_pairs` differs in which pairs on the edge of
  a limit the stereo test keeps. Decide whether `libs/gpu` is built without fast-math
  or the comparisons get a tolerance.
- **The frequency filters on ETH3D.** The benchmark `GPU Frequency` has not run on
  these images, since they were not on the machine that measured the rest.

## Detectors

- **Edge drawing forgets a second strong neighbor.** When `EsdDrawing` and
  the edge linking and pattern detectors turn to one side of an edge, they mean to keep the pixel on the
  other side as a new start if it is stronger than the one straight ahead
  (`vp > v` in `edge/edge_drawing.hpp`, `edge/edge_linking.hpp` and
  `edge/edge_pattern.hpp`). The comparison comes after the value it needs is
  overwritten, so it is never true for one of the two sides. A fix changes the
  lines of `LsdEL` and `LsdEP`: measure them against the ground truth and
  search their presets again.

## Documentation and results

What the library does beyond the thesis is to stand in this repository, with what
was measured. [The start page](../README.md) says where a concept page and a report go,
and [Since the thesis](../since-the-thesis.md) lists what is new. These are the gaps
that are left, in the order to close them; each item is one change.

A report says what was compared, on which data and with which command, and shows the
values before and after. Figures come from data anyone can get.

### Defects found while measuring

- **Color edges add less than in the thesis.** The information gain of color over
  gray edges is 0.3 to 2.1 points lower. Neither gradient as it was in the thesis release
  gives the thesis' values, so it takes the build or the images the thesis used to tell
  why ([measured](../results/thesis-tables.md)).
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
  positive disparity, so wrong matches are triangulated. About a fifth of the kept
  lines are more than 5 % off in depth
  ([report](../results/reconstruction-benchmark.md)).
- **The rotation filter rejects fewer wrong pairs** than before it was written new,
  for example 36 % instead of 55 % at 45°
  ([report](../results/line-matching.md#rotation-filter)).
- **The `wheel` target builds no wheel.** `python3 -m tools.ci.targets run wheel`
  (`.agents/project.toml`) looks for `py_wheel` rules under the C++ roots alone,
  `libs`, while every wheel is in `//python`, so it finds none. A release is not
  affected: `tools/release/build.sh` searches `//python` too.
- **The Line Analyzer spends seconds on dense results.** At 40,000 lines the
  detection takes 50 ms and a run about 8 s: removing the old lines from the
  plot takes over 4 s, and filling the table and the plot over 2 s. Not worth
  fixing: the application stays as a legacy app, beside the web version.
- **The two York Urban scripts write different photos into one folder.** The
  photos of `setup_york_urban.sh` differ from those of
  `setup_york_urban_lines.sh`, so the [detector scores](../results/detector-scores.md) come out only with
  the latter's.
- **LBD gives non-finite descriptor values** for a segment shorter than one pixel,
  and by the same code for any segment whose support region has no gradient:
  the last normalization in `lfd/FeatureDescriptorLBD.hpp` divides by the norm
  without a guard, unlike the two before it.
- **Suspected defects found while documenting the headers.** Found by reading the
  code; confirm each with a test before fixing it.
  - Wrong results: `geometry/line.hpp` `world2line(point)` has no `return`;
    `geometry/cameracv.hpp` never sets `transCV_` in the constructor from camera, translation
    and Rodrigues rotation; `geometry/camera.hpp` scalar and vector `focal2Fov` use different
    formulas; `imgproc/image_operator.hpp` `FastNlMeansOperator` tests `depth() == 3` where it
    means `channels() == 3`; a copied `utility/value_manager.hpp` `ValueManager` still sets the
    parameters of the original.
  - Memory and ranges: `edge/nms.hpp` `EMap8::NUM_DIR` is 4 for 8 directions, so
    `edge/edge_pattern.hpp` and `edge/edge_linking.hpp` can read past a table;
    `edge/edge_simple.hpp` `detect` has no border check; `edge/split.hpp` `ExtSplitCheck` uses
    `cols` as the row stride and narrows `mag_max_`; `lfd/FeatureDescriptor.hpp` `createMat`
    reuses a matrix of another type; `edge/spe.hpp` truncates the offset of integer magnitudes.
  - Does not compile when used: `geometry` `decomposeHom` (2D), `Pose::transform`,
    3D `matxMulDir`, `CameraHom::projectH`, `intersection(const Line&)`, the normal distance
    helpers of `line3.hpp` and the `polygon.hpp` vertex accessors; `edge` `index.hpp`
    (`toVec`), `FitLine::apply` with index iterators, and `process<...>` of
    `NonMaximaSuppression` and `ZeroCrossing`.
- **The doc comment check skips declarations.** `tools/cpp/doc_comments.py` reads
  only the spelling location clang gives, so after a macro from another file (such as
  `CV_8S`) it can take the declarations that follow for another header's. A copy that
  also follows the expansion location reports about 1,000 findings in the library's
  headers that the check passes. Fix the check, then document what it reports.
- **The bindings cannot be built with `--config=release`.**
  `BAZEL_FLAGS=--config=release` fails for `bindings-env`, since
  `tools/bazel/python/bridge.py` passes the flags to `bazel query` too, which does
  not know the config. The reports pass `--compilation_mode=opt` instead.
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
- **The CUDA wheel lacks the notices of Thrust and CUB.** The kernels compile code
  of both in, and `python/THIRD_PARTY_NOTICES.txt` lists only what the CPU wheel
  links. Add their licenses (Apache-2.0, BSD-3-Clause and the parts
  [the license list](../LICENSES.md#bazel-dependencies) names) from the toolkit's
  headers before a CUDA wheel is released.
