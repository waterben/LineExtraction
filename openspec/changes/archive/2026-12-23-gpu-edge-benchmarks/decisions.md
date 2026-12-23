# Decisions

## D-001 -- 2026-12-22 -- proposal -- defaulted
What: a timed calibration pass reads the direction map, the seeds and the magnitude, and leaves the derivatives and the linked maps on the device.
Why: the question was whether to read every result, as the other image operations do; every line detector needs these three, and the policy decides for detectors. `LsdHough` alone reads the derivatives and the direction as well, through `LsdLd`, which computes them for a result it does not use.

## D-002 -- 2026-12-22 -- proposal -- defaulted
What: the calibration runs the edge sources on the noise image the other operations use.
Why: the question was whether noise favors the GPU, since the CPU's time depends on the content. Measured: 38 ns per pixel on noise and 27 to 36 on five photos for the Sobel source, 34 and 27 to 34 for the Laplace source, at nearly the same share of edge pixels; a smooth texture took 19 with a third of them.

## D-003 -- 2026-12-22 -- proposal -- defaulted
What: the multi-threaded baseline is a parallel edge source in the benchmark's support code.
Why: the question was whether a detector needs one, since the library has none; the other GPU rows have a baseline on all cores, and against one thread alone a GPU's gain looks larger than it is.

## D-004 -- 2026-12-22 -- proposal -- defaulted
What: Python gets the edge sources, not the line detectors on them, and `le_edge` gets segment detectors for `int` magnitudes.
Why: the question was whether to bind switched detectors in `le_lsd`; that makes the CPU package's bindings depend on `lib_gpu`. Without the `int` detectors the sources would be of little use, as `le_edge` reads `float` magnitudes.

## D-005 -- 2026-12-22 -- proposal -- defaulted
What: the tests are written with the code, not before it.
Why: the question was whether to stage a red step; the functions and classes do not exist yet, so a red run would be a build error.
