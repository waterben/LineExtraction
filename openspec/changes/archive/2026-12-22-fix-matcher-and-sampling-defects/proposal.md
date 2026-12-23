# Proposal

## Why

The backlog's section "Descriptors and matchers" lists six CPU defects that
change matches or descriptor values. A distance threshold can be set and has no
effect. The motion filter rejects two nearly equal lines whose angles lie on both
sides of 0 degrees. The pairwise matcher uses a line of the wrong image twice.
The interpolators extrapolate just outside the image, `FastMean` reads outside
it, and a left-right descriptor can hold NaN.

## What Changes

- `MotionLineFilter` rejects a pair whose start points and end points are both
  farther apart than `maxPixelDist`, after the previous line has moved by the
  expected movement. 0 sets no limit. `MotionLineMatcher` hands its `distTh` to
  the filter, as before; `MotionPointMatcher` applies `distTh` to the distance of
  a point from its moved predecessor.
- `StereoLineMatcher` and `StereoPointMatcher` reject a match whose descriptor
  distance is above `distTh`. With 0, the default, both keep their present rule:
  no limit for lines, twice the mean distance for points.
- `MotionLineFilter` compares angles around the circle: 1 and 359 degrees are 2
  degrees apart.
- `PairwiseLineMatcher` takes the length of the left line for the left ratio and
  the direction of the right line for the side in the right image. The side
  counts only for a middle point more than 5 pixels, and more than 0.05 of its
  distance, off the line.
- The interpolators with a border find the pixel below a position with floor, so
  a position between -1 and 0 is interpolated with the border. The functions
  without a border check keep the cast.
- `FastMean` samples only the part of the line inside the image, in all three
  forms, returns 0 with variance 0 when nothing is left, and follows the line
  when the step is above 1 pixel, where the cross coordinate moved by one step
  only.
- `GchGradImgInterpolate` clamps the variance at 0, as the other two helpers do.

Not in this change: `Mean` and `MeanSampled`, the bins of `MotionLineFilter` for
a line that leaves the image, and the default thresholds.

## Question

Do the six repairs keep or improve the matching? Yes means: on image pairs with
known correspondences, the share of right matches and their number do not drop
for the stereo, motion and pairwise matchers.

## Impact

- `libs/lfd/include/lfd/`, `libs/imgproc/include/imgproc/interpolate.hpp`,
  `libs/imgproc/include/imgproc/mean.hpp`, their tests.
- Values that change: descriptors of lines within a band's width of the image's
  border; matches of the motion filter around 0 degrees and beyond the distance;
  matches of the pairwise matcher. Line optimization with `FastMean` changes for
  lines at the border and for steps above 1 pixel.
- Documents made stale: `docs/internal/backlog.md`, `libs/lfd/README.md`.
  Still accurate: `docs/LICENSES.md`, `libs/imgproc/README.md`.
- Lister terms: `distTh`, `maxPixelDist`, `FastMean`, `PairwiseLineMatcher`

## Decisions

- The distance options are used rather than dropped: the constructors and the
  Python binding take them, and 0 is documented as "auto" or no limit.
- A motion pair is rejected only when both end points are too far, because a
  detector often finds only a part of the same line in one of the images.
- `StereoLineMatcher` keeps matching without a limit by default. Applying twice
  the mean there, as the point matcher does, would drop matches for every caller.
- `PairwiseLineMatcher` ignores the side of a point within about 3 degrees of a
  line. With the right line's own direction, the noise of the two directions
  gave opposite sides for such points, and the stereo pairs lost 11 percent of
  their right matches; the wrong direction had hidden that. Of the margins 0 to
  1.1 measured, 0.05 is the smallest and keeps the precision; the margin was
  chosen on the same images the results come from.
- The correspondences of the measurement come from the disparity maps of the
  Middlebury stereo pairs and from known movements of the same images. The images
  and the program that measures stay out of the repository.
- Profile balanced: behavior in several headers behind templates, with a
  measurement to judge.
