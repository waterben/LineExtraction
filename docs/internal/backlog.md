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

1. **Sobel kernels of 7 taps and more.** `LsdChains` refuses them, since the device
   was compared with the CPU up to 5 taps only. With 7 taps both give the same
   derivatives, from 9 on they can round them differently. `DetectorProfile` picks 7
   taps on two images of York Urban.
2. **Descriptors that stay on the device** for `SwitchedMatcher`. `LineStream` computes
   them there and downloads them, and the matcher uploads them again. Measure first what
   the two copies take of a frame.

## Detectors

- **`DetectorProfile` is far from the tuned presets.** The "balanced" presets
  reach an F1 of up to 0.22 on York Urban, the profile adapted to the image at
  most 0.16, mainly because its edge thresholds are much lower and its least
  edge lengths much shorter.
- **The `LSD EL` presets do not suit its variants in the analyzer.** The phase
  congruency, SUSAN, RMG and RCMG edge sources scale their magnitude otherwise,
  so "fast" and "balanced" find only a few lines with them. Give them presets of
  their own, or offer none.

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
- **The Cayley form of a line through the origin points elsewhere.** For a
  line without momentum, `Line3::cayleyRepresentationFromPluecker`
  (`geometry/line3.hpp`) builds a matrix from two helper vectors that it does
  not normalize, so it is no rotation: the direction (0.6, 0.8, 0) comes back
  as (0.55, 0.83, 0.12). Only a line along an axis survives. For (1, 1, -1)
  the first helper vector is zero.
- **`Plane::angle` for a line does not compile when it is used.** It reads
  `line.n_`, which `Line3` does not have (`geometry/plane.hpp`).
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
- **`FeatureFilter::filterList` with an output list swaps the indices.** It calls
  `filter(matchIdx, queryIdx)`, so it tests another pair than the one it copies.
  Nothing calls it yet.
- **ARPACK++ and SuperLU are unused.** No target links `@arpackpp` or
  `@superlu`. Remove the two modules from `MODULE.bazel` and the
  local registry, their system packages from `containers/packages/ubuntu-cpp.txt`
  and `ARPACKPP_COPTS` from `tools/bazel/copts.bzl`.
