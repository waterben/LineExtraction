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

## GPU descriptors and matching

Brute-force matching (`SwitchedMatcher` in `libs/gpu`), the LBD descriptor
(`SwitchedLbd`), the left-right descriptor of the stereo and motion matchers
(`SwitchedLrDescriptor`) and their line filters (`SwitchedStereoLineFilter`,
`SwitchedMotionLineFilter`) are done.

- **Stereo and motion matching from end to end on the GPU.** `StereoLineMatcher`
  and `MotionLineMatcher` compute descriptors, filter, compare and check left
  against right. The first two stages have a GPU path. The distance of two
  left-right descriptors is the product of their halves' distances, which
  `SwitchedMatcher` does not compute, and it needs to run on the filter's pairs
  alone. Build a switched matcher of all four stages and time it against the CPU's.

- **The line filters start late on the GPU.** Without a calibration `auto` sends them
  to the GPU from 278 lines per side, but a GTX 1060 wins from about 1000 (motion)
  and 4000 (stereo). One thread tests a first line against every second one, so few lines leave
  most of the card idle: split the second lines among threads and measure again. If
  the crossover stays far above `kDefaultMinPixels`, let an operation bring a default
  threshold of its own.

## Motion line filter

- **Nearly horizontal lines lose their partners.** `MotionLineFilter` compares the
  directions 359 and 1 degree as 358 degrees apart, and looks beside its first bin
  of directions in bin 3 instead of bin 11. A repair changes the pairs, and has to
  change `libs/gpu` with it: `is_pair` in `gpu/detail/line_pairs.hpp` and
  `current_motion_lines` in `src/line_pairs.cpp`.
- **A line inside the image can stop the program.** `pixelOfLine` can end one cell
  above the grid for a line whose right end lies in the top row on the edge of a
  column, a multiple of 1/11 of the width, and `MotionLineFilter::create` then
  fails an assertion or throws. Of random lines whose ends lie on a raster of 20
  pixels in 1920x1080, about 1 in 3000 did. The same happens for a line that the
  movement takes beyond 12/11 of the image, and some lines of the new frame beyond
  about 400 times the image size never end the loop. After a repair,
  `SwitchedMotionLineFilter` need not refuse these lines.

## GPU edge source

`SwitchedEdgeSource` in `libs/gpu` finds and links the edges of a gradient or a
Laplacian on the device. What is left is its measurement:

- **Edge source benchmarks.** Calibration rows, end-to-end `lsd_*` benchmark
  rows and the `le_gpu` binding, for the measurement on the machines with a
  GPU.

## GPU line detector

The detector of [ADR 0100](../adr/0100-link-edge-pixels-in-parallel.md), from the
image to the segments on the device. A private prototype is in `libs/gpu`; each item
is one change, in this order.

1. **The CPU form, fast enough to ship.** `detect_line_chains` visits every pixel
   several times and takes longer than `LsdCC`. Visit the edge pixels only, and
   compare the time with `bench_lsd`'s `LsdCC` rows.
2. **A faster linking on the device.** It takes 10 of 14 ms at 1920x1080 on a
   GTX 1060. The successors are found for every pixel instead of the edge pixels, and
   all edge pixels are ranked in every pass, a second time where a cycle was cut.
   Measure each step first.
3. **The detector as a class.** A detector on `LsdBase` with a name of its own, that
   picks its backend by the policy of `libs/gpu`, with a calibration row, the
   `le_gpu` binding and rows in the `lsd_*` benchmarks. It keeps the settings of the
   prototype and refuses what the device cannot do, or does it on the CPU.
4. **Gap search.** `LsdCC` loses a recall of 0.010 on York Urban without its own.
   Compare with `compare_line_chains`.
5. **Flags.** The complex search, the corner rule and thick pixels, each only if it
   gains accuracy on York Urban.
6. **Segments that stay on the device** for the LBD descriptor, so that only the
   descriptors are downloaded.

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

- **The match radius in `evaluation/python/results.md`.** It says 10 pixels, but its
  pooled F1 of `LsdCC`, 0.065 and 0.171, comes out at 5 pixels in
  `compare_line_chains`; at 10 it is 0.085 and 0.219. Find out which one the script
  used and correct the document.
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

- **Python binding tests that run nothing.** `py-test-exit-check` reads literal
  `py_test` rules, not the `project_pybind_tests` macro, so a binding test
  without a `__main__` block passes under Bazel without running a case, as
  `libs/gpu/python/tests/test_le_gpu.py` did. Let the check read the macro too.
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
- **`LsdEP` runs its segments both ways.** The segments and support points of
  `LsdCC`, `LsdCP` and `LsdEL` always run with the bright side on the left. Of the 20
  that `LsdEP` finds in the image of `test_lsd_support`, 4 have it on the right.
  Make it run all of them the same way and add it to that test.
- **ETH3D depth is read up to three pixels off.** `DepthResampler` in
  `tools/scripts/convert_eth3d.py` stores the depth of whole blocks of 4x4 pixels
  and drops the rest, while `DepthView.lookup` in
  `python/lsfm/synthetic/depth_transfer.py` stretches the grid over the whole
  image. Where a side is no multiple of 4 the position is off, most at the right
  and lower edge. Give `DepthView` the size of a block, test both together with such an
  image, and run the ETH3D part of `line_graph_benchmark` again.
- **LBD and pairwise matcher provenance.** Confirm whether
  `libs/lfd/include/lfd/FeatureDescriptorLBD.hpp` and `PairwiseLineMatcher.hpp`
  were rewritten or copied from Lilian Zhang's LineMatchingLib, and record the
  answer in `docs/LICENSES.md`.
- **qplot3d origin.** Compare `third-party/qplot3d/` with upstream QwtPlot3D
  0.2.x to confirm the version and where the Qt5 changes came from.
- **Wheels without system ARPACK.** `le_lfd` links the system's ARPACK, LAPACK and
  BLAS, so both wheels need `libarpack2t64` installed. Linking them statically or
  bundling them would drop that, at the price of their entry in the wheel's
  licenses.
- **CUDA wheel without cuBLAS.** OpenCV's `cudaarithm` links cuBLAS for `gemm`,
  which nothing here calls, and the wheel requires the package. With nvrtc, which
  it brings along, that is more than half of the download. Building OpenCV without `HAVE_CUBLAS` drops both; it edits the
  OpenCV and opencv_contrib entries of the local registry.
- **Optional contrib wheel.** `le_lsd_contrib` and `le_imgproc_contrib` are not
  in the MIT wheel. If Python users outside Bazel need them, add a separate
  wheel with AGPL-3.0 metadata rather than adding them to `lsfm`.
