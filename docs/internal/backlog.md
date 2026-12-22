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

- **A response that only touches zero counts as a crossing.** In `zc_base`
  (`edge/zc.hpp`), minus, zero, minus still counts as a crossing along rows and
  along columns, although the sign does not change (observed on a test image).
  Decide whether it should.
- **The step of a crossing wraps in a `short` Laplacian.** `edge/zc.hpp` stores
  the difference of two responses in the Laplacian's type, so a step beyond 32767
  wraps and the crossing can be lost (found by reading the code). No code in the
  repository uses a Laplacian that strong.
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
- **`LD_TRACER_DIRMAP` follows one edge polarity only** with the 8-direction
  tracer, the default of `LsdLd` and `LsdLdES`: a Hough line's normal points one
  way, so an edge of the opposite contrast is rejected. `LsdHough` uses the
  4-direction tracer and is not affected.
- **`LsdLdES` sets its two edge sources apart.** A value both sources know, such
  as `nms_th_low`, reaches only its own source when it is set by name or through
  the constructors that take options, and `imageData()` returns the maps of the
  line detector rather than the ones it traced.
- **A 7-tap Sobel and larger saturate `short` on an 8-bit image**, and
  `SobelDerivative::max()` times the intensity wraps around, so
  `gradientRange()`, `magnitudeRange()` and every threshold derived from them
  are arbitrary: on `short` and `int`, `gradientRange().upper` is 12240 for 5
  taps and 32128 for 7 taps, where the real maximum is 163200. The suppression from
  a direction map (`es_use_dir`) also drops a saturated diagonal edge, whose
  pixels tie: unlike the one from the gradient, it does not see the saturation. A
  wider gradient type, a scaled kernel or a saturated range would do.
- **`AbsoluteMagnitude` ignores its magnitude type for an image.** With `short`
  gradients and an `int` magnitude it returns a `CV_16S` image, which saturates
  at 32767, where its scalar form gives 65534. A `DerivativeGradient` on it hands
  that image to `FastNMS8` as `int`, which reads past its end. The test
  `MagnitudeTest.L1Mat` holds the wrong type and has to change with a fix.

## Other

- **Header warnings.** `.bazelrc` requests the `system_include_paths` feature,
  so a target's `includes` reach its dependents as system paths and their
  headers' warnings stay hidden. Without it, `-Werror` rejects
  `libs/lfd/include/lfd/MotionLineFilter.hpp`, `MotionLineMatcher.hpp` and
  `PairwiseLineMatcher.hpp` (sign comparisons, unused parameters and
  variables) and the hidden `OptionManager::setOptionImpl` overloads. Fix the
  headers, then drop the feature.
- **`setOptionImpl(FT)` does not override for `float`.** `GlobalRotationFilter`,
  `StereoLineMatcher` and the other `OptionManager` subclasses declare
  `setOptionImpl(const std::string&, FT)`, while the base's virtual takes
  `double`. For `FT = float` the subclass method is an overload, not an
  override, so an option set through the base may never reach it. A
  using-declaration keeps both visible; decide whether the subclasses should
  take `double`.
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
  every header alone, and eight fail: `edge/segment_sampler.hpp` (pointer and
  reference mix-ups in code no target compiles), `imgproc/magnitude.hpp`,
  `lfd/MotionPointMatcher.hpp`, `lfd/PairwiseLineMatcher.hpp` and the
  `lsd_edlz`, `lsd_edta`, `lsd_ep` and `lsd_fgioi` headers (missing includes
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
