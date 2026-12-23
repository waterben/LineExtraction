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
- **`lineMatching.hpp` ignores a mask.** `lineMatchingLsdAndCV(cam0, cam1, lines0,
  lines1, mask)` never passes its mask on. The header also puts `using namespace cv`
  and a `typedef double FT` into every file that includes it.

## Other

- **Notebooks that no longer run.** `make test-notebooks` runs each notebook
  under `examples/notebooks/` in a fresh kernel. Nine predate that check and
  fail, so `tools/notebooks/not-run.txt` leaves them out, each with its
  reason: four use `LsdFGioi` or `SusanGradient`, which moved to the
  `le_lsd_contrib` and `le_imgproc_contrib` modules; three need the MDB or
  BSDS500 images, which a fresh checkout does not have (a notebook in the
  gate needs no download, so these either ship a small sample or move to
  `docs/untracked/`); two call the bindings in ways they no longer support.
  Fix one, then remove its line.
- **Doc comments the check does not accept yet.** About 1,700 findings in
  `tools/cpp/doc-comments-baseline.txt`, mostly comments without `@brief`
  and parameters without `@param`. Fix a header's, then rewrite the list.
- **Pixel positions of the photo annotations.** The detectors put the center of
  the first pixel at 0, the ground truth files of Wireframe put it at 0.5 and
  those of York Urban at 1. `junction_benchmark` corrects for it; the other
  tools that compare detections with these files do not. Correct it once, in
  `tools/scripts/convert_ground_truth.py`, and measure again.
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
- **Optional contrib wheel.** `le_lsd_contrib` and `le_imgproc_contrib` are not
  in the MIT wheel. If Python users outside Bazel need them, add a separate
  wheel with AGPL-3.0 metadata rather than adding them to `lsfm`.
