# Proposal

## Why

The backlog lists CPU defects in the line descriptors and matchers of
`libs/lfd` that no change has taken up. Seven of the nine sampling helpers in
`GenericDescriptor.hpp` do not compile with `LineSegment`, the default helper of
`FdcGeneric` and `FdcGenericLR` among them, and `GchGradImgMean` writes more
values than it declares. `LinearInterpolator::get` reads a row outside the
image. An option set through `OptionManager` never reaches a matcher or filter:
with `FT = float` their `setOptionImpl` does not even override the base's. Two
headers do not compile on their own, and the warnings of three more are hidden
by a Bazel feature.

## What Changes

- `LinearInterpolator::get` reads border rows through the border rule of the
  overload, in all three overloads, instead of past the image. The border
  overloads of `LinearInterpolator` and `CubicInterpolator` apply that rule at
  whole positions too, and the row and column forms with a border compile.
- `GchImgInterpolate` and `GchGradInterpolate` compile with `LineSegment` and
  are tested against sums computed independently of them. A single band of equal
  values has deviation 0, not NaN from a variance rounded below 0. The descriptors'
  constructors from a pointer compile.
- The mean and iterate variants (`GchImgMean`, `GchGradMean`, `GchGradImgMean`,
  `GchImgIterate`, `GchGradIterate`, `GchGradImgIterate`) are removed.
- Every `OptionManager` subclass in `libs/lfd` that registers an option applies
  it: `setOptionImpl` overrides the base's with `double`. One that registers
  none has no `setOptionImpl`. `getMatcher()` of the matchers compiles, so the
  options of the matcher inside can be set. The matching still does not read
  `distTh` and `maxPixelDist`, which the backlog records.
- `StereoPointMatcher` keeps the distance threshold and the matcher settings its
  constructor takes, instead of asserting on an uninitialized value.
- `MotionPointMatcher.hpp` and `PairwiseLineMatcher.hpp` compile on their own.
- The headers a library target compiles have no warnings when searched with `-I`,
  and `.bazelrc` no longer asks for `system_include_paths`.
- Three defects the hidden warnings pointed at are fixed: `Plane::rotate` keeps
  the plane at its distance from the center of the rotation, uses the pivot, and
  compiles with a rotation vector; `MotionLineFilter` looks at the last angular
  bin beside the first one instead of at the fourth; the distance of two
  `MotionDescritpor` compiles.

Not in this change: any value `GchGradImgInterpolate` computes, the matching
rules, the headers of `libs/edge`, `libs/imgproc` and `libs/lsd` that do not
compile on their own, and virtual calls from constructors.

## Question

Can every listed defect be closed without changing a value the left-right
descriptor or the matchers compute today? Yes means: the existing tests of
`libs/lfd`, C++ and Python, pass unedited beside the new ones.

## Impact

- `libs/lfd/include/lfd/`, `libs/imgproc/include/imgproc/interpolate.hpp`, their
  tests, `.bazelrc`, `tools/cpp/doc-comments-baseline.txt`; other headers under
  `libs/` only where dropping the feature shows a warning.
- Documents made stale: `docs/internal/backlog.md`, `libs/lfd/README.md`.
  Still accurate: `docs/LICENSES.md`, `libs/imgproc/README.md`.
- Lister terms: `system_include_paths`, `GchImgMean`, `setOptionImpl`,
  `MotionPointMatcher`, `PairwiseLineMatcher`

## Decisions

- Remove the six mean and iterate helpers instead of repairing them. Five never
  compiled and the sixth has no user; the interpolator parameter of the three
  that stay already selects nearest or linear sampling. Repairing the mean ones
  would also need `FastMean` to stop reading outside the image.
- `GchGradImgInterpolate` is not touched: the stereo and motion matchers use it.
- `setOptionImpl` takes `double` everywhere, as the base declares, so no
  using-declaration is needed.
- Profile balanced: work across several headers with behavior behind templates.
