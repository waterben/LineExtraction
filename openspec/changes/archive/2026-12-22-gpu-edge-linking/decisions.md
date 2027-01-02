# Decisions

## D-001 -- 2026-12-22 -- proposal -- defaulted
What: `threshold` takes a `ThresholdOtsu` and returns its value; no option thresholds an image with Otsu inside `process`.
Why: the question was how Otsu enters the edge source; the CPU source has no such option, and the one use in the repository estimates from a processed image's magnitude.

## D-002 -- 2026-12-22 -- proposal -- defaulted
What: `hysteresis_binary` keeps ignoring edge pixels of direction 0 that are not seeds, on both backends.
Why: the question was whether to fix the CPU function on the way; it changes the segments `LsdHough` finds, which this change promises to keep.

## D-003 -- 2026-12-22 -- proposal -- defaulted
What: the tests are written with the code, not before it.
Why: the question was whether to stage a red step; nearly every case compares with CPU code that exists, and the device cases cannot run red on a machine without a GPU.
