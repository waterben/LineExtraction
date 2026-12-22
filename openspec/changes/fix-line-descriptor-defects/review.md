# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- 6800ab4.. -- WP-002 Options of the matchers and filters

Reviewed by a fresh opus agent, read-only, together with WP-001.

- `StereoPointFilter` kept the reduced number of bins when a later `height`
  raised the image height again. Fixed: the asked number is kept and applied on
  every height, `test_point_matchers.cpp::StereoFilterFollowsANewHeight`.
- `distTh` of the matchers and `maxPixelDist` of `MotionLineFilter` are stored
  but no matching reads them, so setting them has no effect on a result. Not
  changed here, since it would change matches. The comments say so and the
  backlog has an item.
- `MotionPointMatcher`'s options had no test. Fixed:
  `test_point_matchers.cpp::MotionMatcherAppliesOptions`.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 6800ab4.. -- WP-001 Sampling helpers

- `FixedBorderInterpolator` and `Fixed2BorderInterpolator` handed their integer
  border value to the overload with a separate border for x and y. Fixed: the
  value is cast to the element type, `test_interpolate.cpp::FixedBordersReachTheInterpolator`.
- Their `getY` did not take the column count. Fixed, same test.
- The README described the weighting of the bands wrongly, and the proposal's
  sentence on equal values held for one band only. Both corrected.
- Two statements were not as clang-format writes them. Fixed.
- `dsc_test.cpp` had lost its CRLF line endings. Restored.
- A position between -1 and 0 is extrapolated instead of interpolated with the
  border, since the cast to `int` rounds toward 0. Not changed here, since it
  changes values next to the border for every user; the backlog has an item.
