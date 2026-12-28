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

- **Descriptors that stay on the device** for `SwitchedMatcher`, which uploads what
  `LineStream` gives. On a GTX 1060 the two uploads of a match take 0.2 ms with 1000
  lines a side and 0.3 ms with 2500, which is 3 to 8 percent of the match. The host
  needs the descriptors either way, since it computes the distances of the matches.

## GPU line detector

The detector of [ADR 0100](../adr/0100-link-edge-pixels-in-parallel.md), from the
image to the segments on the device. It is `LsdChains` in `libs/gpu`.

- **Sobel kernels of 9 taps and more.** `LsdChains` refuses them, since the device
  can round their derivatives differently from the CPU.

## Documentation and results on the GPU

The library README, the specs and `evaluation/performance/README.md` cover the GPU
code. These gaps are left:

- **Two decision records with the number 0100.** `main` has its own ADR 0100 and
  further records after it. When `main` is merged, give
  [the one on the line detector](../adr/0100-link-edge-pixels-in-parallel.md) the next
  free number, in its title, its file name and every link to it.
- **York Urban scores with the older annotation.** The scores of the GPU detector count
  only the lines along the three main directions of a scene, so they cannot be compared
  with the detector scores on `main`, which use the annotation of every line. When
  `main` is merged, score again with that one.
- **Pages for the GPU in `docs/concepts` and `docs/results`.** `main` gets these two
  folders, with a page per idea and a report per question. When it is merged, split
  the measurements of `evaluation/performance/README.md` into reports there, one per
  topic.
- **The frequency filters on ETH3D.** The benchmark `GPU Frequency` has not run on
  these images, since they were not on the machine that measured the rest.

## Detectors

- **`DetectorProfile` is far from the tuned presets.** The "balanced" presets
  reach an F1 of up to 0.22 on York Urban, the profile adapted to the image at
  most 0.16, mainly because its edge thresholds are much lower and its least
  edge lengths much shorter.
- **The `LSD EL` presets do not suit its variants in the analyzer.** The phase
  congruency, SUSAN, RMG and RCMG edge sources scale their magnitude otherwise,
  so "fast" and "balanced" find only a few lines with them. Give them presets of
  their own, or offer none.
- **Preset optimization counts a parameter set twice when it is drawn twice.**
  `merge_scores` (`evaluation/python/tools/optimize_presets.py`) then adds its
  scores twice and divides by the images once. With real-valued parameters this is
  very unlikely. Drop the repeated samples of a run.

## Other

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
