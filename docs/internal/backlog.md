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
(`SwitchedLrDescriptor`), their line filters (`SwitchedStereoLineFilter`,
`SwitchedMotionLineFilter`) and both matchers from end to end
(`SwitchedStereoLineMatcher`, `SwitchedMotionLineMatcher`) are done.

- **The calibration times the line matchers on lines without partners.**
  `lsfm_gpu_calibrate` draws the two sets of lines apart from each other. The CPU
  path describes only lines with a candidate, so at few lines it does less work
  than on two views of a scene, and the crossover of `match.stereo` and
  `match.motion` comes out near 250000 line pairs. `bench_line_matcher`, whose
  lines have partners, puts it between 10000 and 90000. A file of a calibration
  replaces the default threshold with the higher one. Draw the second set as the
  first moved by a few pixels, and measure again.

- **Reading the kept pairs is most of a large line filter call.** At 10000 lines
  per side the host of the GTX 1060 machine takes 12.9 of the 21 ms of the stereo
  filter to read the pairs from the bits, and 3 to 5 of them count the bits to
  reserve the list: `line_filter.cpp` is built without the processor's popcount
  instruction. Count on the device, or do without the count, and time it again.
  The kernel with one thread per first line, which wrote a list on the device, was
  about 12 % faster for this one case at the same GPU clock, and slower in every
  other one.

## GPU line detector

The detector of [ADR 0100](../adr/0100-link-edge-pixels-in-parallel.md), from the
image to the segments on the device. It is `LsdChains` in `libs/gpu`; each item
is one change, in this order.

1. **Gap search.** `LsdCC` loses a recall of 0.010 on York Urban without its own.
   Compare with `compare_line_chains`.
2. **Flags.** The complex search, the corner rule and thick pixels, each only if it
   gains accuracy on York Urban.
3. **Sobel kernels of 7 taps and more.** `LsdChains` refuses them, since the device
   was compared with the CPU up to 5 taps only. With 7 taps both give the same
   derivatives, from 9 on they can round them differently. `DetectorProfile` picks 7
   taps on two images of York Urban.
4. **Descriptors that stay on the device** for `SwitchedMatcher`. `LineStream` computes
   them there and downloads them, and the matcher uploads them again. Measure first what
   the two copies take of a frame.

## Edge detection

- **The search for "fast" presets ignores how much it finds.**
  `optimize_presets.py` takes the parameters with the highest precision, so among
  many samples it picks a set that finds almost nothing: of 300 samples for
  `LsdHoughP`, the winner finds 11 lines per York Urban image and 2 per Wireframe
  image, so its "fast" preset was not replaced. Give this target a lowest recall
  before the other detectors, tuned with 10 samples, are tuned with more.

## Descriptors and matchers

- **`Mean` reads outside the image.** `imgproc/mean.hpp` trims the line to a box
  that ends one pixel too late, and samples a line that lies outside the image
  untrimmed. `FastMean` in the same file shows a way to stay inside.
- **`MeanSampled` and `FastMeanSampled` take the wrong distance.** They subtract
  1 from the length divided by the number of samples, so a line with fewer
  pixels than samples gets a distance of 0 or below. `Mean` then never ends or
  returns 0.
- **`MotionLineFilter` and lines outside the image.** A previous line that the
  expected movement carries out of the image stops the program with an assertion
  or an exception, because its cells do not exist. The cells of the new lines
  also use another scale than the ones of the previous lines (12 against 11
  cells per image side), so the search is lopsided toward the right and bottom.
  Even a line inside the image can end one cell above the grid: one whose right end
  lies in the top row on a multiple of 1/11 of the width. Some lines of the new frame
  beyond about 400 times the image size never end the loop in `pixelOfLine`. After
  a repair, `SwitchedMotionLineFilter` need not refuse these lines.
- **`lineMatching.hpp` ignores a mask.** `lineMatchingLsdAndCV(cam0, cam1, lines0,
  lines1, mask)` never passes its mask on. The header also puts `using namespace cv`
  and a `typedef double FT` into every file that includes it.

## Other

- **`LsdLd` computes results that nobody asked for.** Its `detect` calls
  `imageData("canny_map")` of `LdHough`, which fills every image of the detector: the
  derivatives, the direction and the magnitude beside the binary edge map. `LsdHough`
  pays for them on every image, and with a `SwitchedEdgeSource` they are downloaded
  from the GPU. Read the binary map alone.
- **Python binding tests that run nothing.** `py-test-exit-check` reads literal
  `py_test` rules, not the `project_pybind_tests` macro, so a binding test
  without a `__main__` block passes under Bazel without running a case, as
  `libs/gpu/python/tests/test_le_gpu.py` did. Let the check read the macro too.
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
- **Doc comments the check does not accept yet.** About 1,700 findings in
  `tools/cpp/doc-comments-baseline.txt`, mostly comments without `@brief`
  and parameters without `@param`. Fix a header's, then rewrite the list.
- **Pixel positions of the photo annotations.** The detectors put the center of
  the first pixel at 0, the ground truth files of Wireframe put it at 0.5 and
  those of York Urban at 1. `junction_benchmark` corrects for it; the other
  tools that compare detections with these files do not. Correct it once, in
  `tools/scripts/convert_ground_truth.py`, and measure again.
- **ETH3D depth is read up to three pixels off.** `DepthResampler` in
  `tools/scripts/convert_eth3d.py` stores the depth of whole blocks of 4x4 pixels
  and drops the rest, while `DepthView.lookup` in
  `python/lsfm/synthetic/depth_transfer.py` stretches the grid over the whole
  image. Where a side is no multiple of 4 the position is off, most at the right
  and lower edge. Give `DepthView` the size of a block, test both together with such an
  image, and run the ETH3D part of `line_graph_benchmark` again.
- **`LsdCP` swaps its two thresholds.** Its constructor passes `th_high` and
  `th_low` to `LsdCCBase` in the wrong order (found by reading the code), so the
  defaults keep only pixels above the upper threshold. Values set by name are not
  affected. Swap them back, then measure the detector again.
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
- **Optional contrib wheel.** `le_lsd_contrib` and `le_imgproc_contrib` are not
  in the MIT wheel. If Python users outside Bazel need them, add a separate
  wheel with AGPL-3.0 metadata rather than adding them to `lsfm`.
