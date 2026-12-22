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
- **`LineTracer::tracePoints` with indexes does not build.** The overloads of
  `tracePoints` (`edge/line_tracer.hpp`) that take indexes compile in no
  program: they assign to `const` points, and the forwarding overloads pass
  their arguments in the wrong order. No overload of `tracePoints` hands the `id`
  it takes to its segments. No code calls the ones with indexes; fix or remove
  them.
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

- **Clang-tidy skips the libraries' headers.** `tools/cpp/clang_tidy.py` builds
  its database with the `system_include_paths` feature, so clang-tidy stays
  silent about a header another target includes. Without it, 48 headers have
  about 170 findings, `signed char` conversions and parameters passed by value
  the most common. Fix them, then drop the feature there.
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

- **`Plane` calls a line parallel when it runs against the normal.**
  `Plane::intersection` for a line (`geometry/plane.hpp`, both overloads)
  tests `nu <= tau` without the absolute value, so it finds no intersection
  for a line that meets the plane from the front. Tutorial 7 uses an upward
  line for that reason. The check for two parallel planes assigns a cross
  product to a scalar and would not compile if it were used.
- **RCMG leaves a margin of its result unset.** `rcmg_core.hpp` creates the
  magnitude and derivative images without clearing them and then skips
  `(mask - 1) / 2` pixels at each side, one more at the bottom. What was in
  memory stays there, NaN included. The notebooks crop the margin.
- **`PrecisionOptimize` ignores parameter names it does not know.** A
  misspelled name in the dictionary raises no error, so the default stays in
  force unnoticed.
- **The `optimize_line` doc strings give the wrong sign.** They say it returns
  the negative of the mean gradient it maximized; it returns the positive value
  (`libs/algorithm/python/src/algorithm_binding.cpp`).
- **A debug print in `Line3`.** `geometry/line3.hpp` writes "shift and negate
  reached!" to the standard output.
- **Painted patterns do not lie on the surfaces.** `render_textured`
  (`python/lsfm/synthetic/renderer.py`) paints the brick, shingle and grass
  patterns in image space, starting at the bounding box of each face. In a
  stereo pair their lines get the depth of the box's corner, not of the
  surface: 18 of the 47 lines `demo_stereo_reconstruction` keeps are off by
  10 % or more, with a reprojection error near zero. Map the pattern onto the
  face instead.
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
- **`LsdEP` runs its segments both ways.** The segments and support points of
  `LsdCC`, `LsdCP` and `LsdEL` always run with the bright side on the left. Of the 20
  that `LsdEP` finds in the image of `test_lsd_support`, 4 have it on the right.
  Make it run all of them the same way and add it to that test.
- **LBD and pairwise matcher provenance.** Confirm whether
  `libs/lfd/include/lfd/FeatureDescriptorLBD.hpp` and `PairwiseLineMatcher.hpp`
  were rewritten or copied from Lilian Zhang's LineMatchingLib, and record the
  answer in `docs/LICENSES.md`.
- **qplot3d origin.** Compare `third-party/qplot3d/` with upstream QwtPlot3D
  0.2.x to confirm the version and where the Qt5 changes came from.
- **Optional contrib wheel.** `le_lsd_contrib` and `le_imgproc_contrib` are not
  in the MIT wheel. If Python users outside Bazel need them, add a separate
  wheel with AGPL-3.0 metadata rather than adding them to `lsfm`.
