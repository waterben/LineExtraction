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

- **The search for "fast" presets ignores how much it finds.**
  `optimize_presets.py` takes the parameters with the highest precision, so among
  many samples it picks a set that finds almost nothing: of 300 samples for
  `LsdHoughP`, the winner finds 11 lines per York Urban image and 2 per Wireframe
  image, so its "fast" preset was not replaced. Give this target a lowest recall
  before the other detectors, tuned with 10 samples, are tuned with more.

## Descriptors and matchers

- **`lineMatching.hpp` ignores a mask.** `lineMatchingLsdAndCV(cam0, cam1, lines0,
  lines1, mask)` never passes its mask on. The header also puts `using namespace cv`
  and a `typedef double FT` into every file that includes it.

## Other

- **`Plane` calls a line parallel when it runs against the normal.**
  `Plane::intersection` for a line (`geometry/plane.hpp`, both overloads)
  tests `nu <= tau` without the absolute value, so it finds no intersection
  for a line that meets the plane from the front. Tutorial 7 uses an upward
  line for that reason. The check for two parallel planes assigns a cross
  product to a scalar and would not compile if it were used.
- **`LineSegment::trim2Box` keeps segments beside the box.** For a segment that
  lies outside the box, but whose infinite line meets it (`geometry/line.hpp`),
  it returns true and moves both ends to the point where that line enters the
  box, instead of returning false. `LineTracer` works around it, `Mean` no longer
  uses it. `detail::clipRange` in the same file gives the right answer.
- **`LsdEP::edge()` does not compile when it is used.** The type `Edge` in
  `lsd/lsd_ep.hpp` leaves out the number of directions, so it names another class
  than the member the function returns.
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
- **Rotation filter used the wrong way round.** `reconstruct_lines_stereo` in
  `python/lsfm/reconstruction.py` and `evaluation/python/tools/diag_stereo.py`
  keep the pairs for which `GlobalRotationFilter.filter` returns true, but true
  means reject: on the synthetic church they keep the 73 of 130 pairs that do not
  fit. Skip the pair when the filter returns true, and add a test.
- **`FeatureFilter::filterList` with an output list swaps the indices.** It calls
  `filter(matchIdx, queryIdx)`, so it tests another pair than the one it copies.
  Nothing calls it yet.
- **ARPACK++ and SuperLU are unused.** No target links `@arpackpp` or
  `@superlu`. Remove the two modules from `MODULE.bazel` and the
  local registry, their system packages from `containers/packages/ubuntu-cpp.txt`
  and `ARPACKPP_COPTS` from `tools/bazel/copts.bzl`.
- **qplot3d origin.** Compare `third-party/qplot3d/` with upstream QwtPlot3D
  0.2.x to confirm the version and where the Qt5 changes came from.
- **Optional contrib wheel.** `le_lsd_contrib` and `le_imgproc_contrib` are not
  in the MIT wheel. If Python users outside Bazel need them, add a separate
  wheel with AGPL-3.0 metadata rather than adding them to `lsfm`.
