# Backlog

Open work that has no branch yet. An item becomes a change on the branch that
executes it and is ticked off (removed) in that same change.

## Continuous integration

CI runs `make check` on every ready pull request (see
[CI](../development/ci.md)), with the license check, the core-only build and
the `py_test` exit-status check among its steps. These checks are still to
come; each one would have caught a bug that was fixed by hand instead.

- **`-ffast-math` removal.** Release builds no longer use `-ffast-math`. Run the
  Google Benchmark targets (`//libs/lsd:bench_lsd` and others) before and after
  to record the cost, on a fixed machine.

## Edge detection

- **Borders of the zero crossing detectors.** The loops of `edge/zc.hpp` read
  outside the image for some values of `nms_border`. `FastZC` and `zc_base` keep
  no lower bound, so a border of 0 reads before the first row; `zc_base` also
  reads two rows below the pixel, so a border of 1 is too small for it. A border
  that covers the image makes a row loop start past its last row and never meet
  its end condition. Reuse the border helpers of the non-maximum suppression in
  `edge/nms.hpp`, keeping the larger bound `zc_base` needs.
- **Hough results to measure again.** The binary edge map now follows every edge
  the direction map holds, so the Hough detectors get more edge pixels. The
  `LsdHoughP` scores in `evaluation/python/results.md`, its presets in
  `resources/presets/lsd_presets.json` and their copy in
  `apps/line_analyzer/README.md` were measured before that. Run the evaluation
  again and tune the presets anew.
- **The line tracer searches along the line instead of across it.** For a line
  whose main axis is x, `LineTracer` (`edge/line_tracer.hpp`) looks for an edge
  pixel at neighboring columns, never at neighboring rows, and the same in y. A
  Hough line that rounds to the row beside a horizontal edge traces nothing: with
  the default `hough_rho` of 1.5, `LsdLd` finds no segment on a clean edge in row
  99 of a 200 x 200 image. The fix changes the segments of every Hough detector.
- **The line tracer passes a line's number as its flags.** It calls
  `EdgeSegment(beg, end, id)`, whose third parameter is the flags, so every odd
  line counts as reversed and every `id()` is 0. A segment's direction then
  depends on its line's position in the list.
- **Point tracing over pixel indices does not compile.** The overloads of
  `tracePoints` in `edge/line_tracer.hpp` that take indices assign to `const`
  points, and those that forward to them pass 0 for the image width.
- **`LD_TRACER_DIRMAP` follows one edge polarity only** with the 8-direction
  tracer, the default of `LsdLd` and `LsdLdES`: a Hough line's normal points one
  way, so an edge of the opposite contrast is rejected. `LsdHough` uses the
  4-direction tracer and is not affected.
- **`LsdLdES` sets its two edge sources apart.** A value both sources know, such
  as `nms_th_low`, reaches only its own source when it is set by name or through
  the constructors that take options, and `imageData()` returns the maps of the
  line detector rather than the ones it traced.

## Descriptors and matchers

Each of these changes matches or descriptor values, so measure the matching
before and after.

- **Distance thresholds without effect.** The line and point matchers of
  `libs/lfd` store `distTh` and `MotionLineFilter` stores `maxPixelDist`, but no
  matching reads them. Use them, or drop the options.
- **Angles around 0 degrees.** `MotionLineFilter::filter` compares two angles
  without wrapping, so lines at 1 and 359 degrees are 358 degrees apart and never
  match.
- **`PairwiseLineMatcher` mixes its two images.** The length ratio of a left line
  is computed with the length of the right line, and the side a right line lies
  on with the direction of the left one.
- **Samples just outside the image.** The interpolators cast a position to `int`,
  which rounds toward 0, so a position between -1 and 0 is extrapolated from the
  first two pixels instead of interpolated with the border.
- **`FastMean` leaves the image.** `imgproc/mean.hpp` trims the line to the image
  and then samples the untrimmed one, bounded along its main axis only, and
  leaves the variance unset when nothing is sampled.
- **`GchGradImgInterpolate` with one band.** On equal float values rounding can put
  the variance just below 0, and its root is NaN. `GchImgInterpolate` and
  `GchGradInterpolate` clamp it.

## Other

- **Header warnings no build shows.** `lfd/lineMatching.hpp`, `lfd/FeatureTools.hpp`,
  `utility/camera_utilities.hpp`, `edge/segment_sampler.hpp` and `lsd/lsd_edta.hpp`
  warn under the libraries' flags, but no target with those flags includes them.
  Give each a test that does, and fix it.
- **Virtual calls from constructors.** The quadrature and phase-congruency
  filters in `libs/imgproc` (`QuadratureS`, `QuadratureSF`, `QuadratureG2`,
  `QuadratureLGF`, `PCLgf`, `PCMatlab`, `PCLSq`) and the LBD, OpenCV LBD and
  generic LR descriptor creators in `libs/lfd` call their own virtual
  `process()`, `odd()`, `even()`, `create_kernels()` or `setData()` from a
  constructor. Qualify those calls with the class name (same behavior, made
  explicit), then drop `clang-analyzer-optin.cplusplus.VirtualCall` from
  `.clang-tidy`'s exclusions.

- **Notebooks that no longer run.** `make test-notebooks` runs each notebook
  under `examples/notebooks/` in a fresh kernel. Nine predate that check and
  fail, so `tools/notebooks/not-run.txt` leaves them out, each with its
  reason: four use `LsdFGioi` or `SusanGradient`, which moved to the
  `le_lsd_contrib` and `le_imgproc_contrib` modules; three need the MDB or
  BSDS500 images, which a fresh checkout does not have (a notebook in the
  gate needs no download, so these either ship a small sample or move to
  `docs/untracked/`); two call the bindings in ways they no longer support.
  Fix one, then remove its line.
- **Headers that do not compile on their own.** `make doc-check-cpp` parses
  every header alone, and five fail: `edge/segment_sampler.hpp` (pointer and
  reference mix-ups in code no target compiles), `imgproc/magnitude.hpp` and the
  `lsd_edlz`, `lsd_ep` and `lsd_fgioi` headers (missing includes
  or contrib dependencies). Each is in `tools/cpp/doc-comments-baseline.txt`
  as "clang could not parse this header"; make one self-contained, then
  remove its line.
- **Doc comments the check does not accept yet.** About 1,700 findings in
  `tools/cpp/doc-comments-baseline.txt`, mostly comments without `@brief`
  and parameters without `@param`. Fix a header's, then rewrite the list.
- **Pixel positions of the photo annotations.** The detectors put the center of
  the first pixel at 0, the ground truth files of Wireframe put it at 0.5 and
  those of York Urban at 1. `junction_benchmark` corrects for it; the other
  tools that compare detections with these files do not. Correct it once, in
  `tools/scripts/convert_ground_truth.py`, and measure again.
- **Graph matching on photos with depth.** `LineGraphMatcher` is measured on
  flat photographed scenes and on one small rendered scene with depth, with about
  13 segments in a view. Score it on photos whose cameras and depth are known,
  such as ETH3D (`lsfm.data.TestImages.eth3d_scene`), and see there whether the
  graph descriptor helps, which it does not on the rendered scene.
- **Support segments of `LsdCC` and `LsdCP`.** `LsdCC::lineSupportSegments()`
  returns the chains before the split and `segments()` the pieces after it, the
  reverse of their names. `LsdCP::lineSupportSegments()` does not compile once it
  is used, and would list the short pieces `computeLines()` leaves out;
  `LsdCP::segments()` starts with empty ranges, from a `resize` that should be a
  `reserve`. Make both follow `LsdExt`, with one support range per segment; `LineGraph` can then
  use their support points and chains.
- **LBD and pairwise matcher provenance.** Confirm whether
  `libs/lfd/include/lfd/FeatureDescriptorLBD.hpp` and `PairwiseLineMatcher.hpp`
  were rewritten or copied from Lilian Zhang's LineMatchingLib, and record the
  answer in `docs/LICENSES.md`.
- **qplot3d origin.** Compare `third-party/qplot3d/` with upstream QwtPlot3D
  0.2.x to confirm the version and where the Qt5 changes came from.
- **Optional contrib wheel.** `le_lsd_contrib` and `le_imgproc_contrib` are not
  in the MIT wheel. If Python users outside Bazel need them, add a separate
  wheel with AGPL-3.0 metadata rather than adding them to `lsfm`.
