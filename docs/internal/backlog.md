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

## Generic descriptor helpers

- **Repair or remove the helpers nothing can use.** Seven of the nine helpers in
  `GenericDescriptor.hpp` do not compile with `LineSegment`: they still assign
  its points to `cv::Point_`. `GchImgInterpolate`, one of them, is the default
  of `FdcGeneric` and `FdcGenericLR`. `GchGradImgMean` also declares 8 values per
  band and writes 10, one of them twice. `GchImgMean` compiles and has no user.
  Each one kept needs a test.
- **`LinearInterpolator` reads outside the image.** `LinearInterpolator::get` in
  `interpolate.hpp` calls `src.at(yi, xi)` without checking `yi` where `y` is a
  whole number and `x` is not, so a row above or below the image is read from
  other memory. A debug build stops with OpenCV's assertion.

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

- **Borders of the zero crossing detectors.** The loops of `edge/zc.hpp` read
  outside the image for some values of `nms_border`. `FastZC` and `zc_base` keep
  no lower bound, so a border of 0 reads before the first row; `zc_base` also
  reads two rows below the pixel, so a border of 1 is too small for it. A border
  that covers the image makes a row loop start past its last row and never meet
  its end condition. Reuse the border helpers of the non-maximum suppression in
  `edge/nms.hpp`, keeping the larger bound `zc_base` needs.
- **The zero crossings test a zero on one side twice.** `zc_base` (`edge/zc.hpp`)
  ignores a crossing next to two zeros in a row. Below a pixel it looks at both; to
  the right it looks at the first one twice, so it drops a crossing that ends in a
  single zero. A fix changes the edges `EdgeSourceLAPLACE` finds, and has to change
  `libs/gpu/src/crossing_kernel.cu` with it.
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

## Other

- **The match radius in `evaluation/python/results.md`.** It says 10 pixels, but its
  pooled F1 of `LsdCC`, 0.065 and 0.171, comes out at 5 pixels in
  `compare_line_chains`; at 10 it is 0.085 and 0.219. Find out which one the script
  used and correct the document.
- **`DerivativeGradient`'s default magnitude reads outside its memory.** The class
  defaults to an `int` magnitude and to `Magnitude`, whose square root needs `float`
  or `double`: `cv::sqrt` on the `int` image then reads and writes past its end.
  `DerivativeGradient<uchar, short, int, float, SobelDerivative>` does this when its
  magnitude is read. Refuse the combination at compile time, or change a default.
- **`LsdLd` computes results that nobody asked for.** Its `detect` calls
  `imageData("canny_map")` of `LdHough`, which fills every image of the detector: the
  derivatives, the direction and the magnitude beside the binary edge map. `LsdHough`
  pays for them on every image, and with a `SwitchedEdgeSource` they are downloaded
  from the GPU. Read the binary map alone.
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
- **Optimized CPU wheel.** `tools/release/build.sh` builds the CPU wheel without
  a compilation mode, which is Bazel's fastbuild and passes no `-O` to the
  repository's own code; `docs/BAZEL.md` calls that build optimized. On one cloud
  machine `LsdCC` took 138 ms on a 1920x1080 test image from that wheel and 13 ms
  from the CUDA wheel, which is built with `--config=release`. Build both that way
  and correct the document.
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
