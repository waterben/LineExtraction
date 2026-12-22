# Decisions

## D-001 -- 2026-12-22 -- proposal -- defaulted
What: a timed calibration pass reads the direction map, the seeds and the magnitude, and leaves the derivatives and the linked maps on the device.
Why: the question was whether to read every result, as the other image operations do; every line detector reads these three and none reads the rest by default, and the policy decides for detectors.

## D-002 -- 2026-12-22 -- proposal -- defaulted
What: the calibration runs the edge sources on smooth random texture instead of the noise image the other operations use.
Why: the question was whether one image serves all; the time of the CPU's suppression depends on the content, and noise is its worst case.

## D-003 -- 2026-12-22 -- proposal -- defaulted
What: the multi-threaded baseline is a parallel edge source in the benchmark's support code.
Why: the question was whether a detector needs one, since the library has none; the other GPU rows have a baseline on all cores, and against one thread alone a GPU's gain looks larger than it is.

## D-004 -- 2026-12-22 -- proposal -- defaulted
What: Python gets the edge sources, not the line detectors on them, and `le_edge` gets segment detectors for `int` magnitudes.
Why: the question was whether to bind switched detectors in `le_lsd`; that makes the CPU package's bindings depend on `lib_gpu`. Without the `int` detectors the sources would be of little use, as `le_edge` reads `float` magnitudes.

## D-005 -- 2026-12-22 -- proposal -- defaulted
What: the tests are written with the code, not before it.
Why: the question was whether to stage a red step; the functions and classes do not exist yet, so a red run would be a build error.
