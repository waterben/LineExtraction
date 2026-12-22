# Decisions

## D-001 -- 2026-12-22 -- proposal -- accepted
What: the LBD descriptor asks the backend policy with the number of sampled pixels (line length times 63 rows, summed over the lines), so `min_pixels` counts those until a calibration holds `lbd.9x7`.
Why: should the size be the number of lines instead? Lines differ in length by a factor of ten and more, and the CPU's time follows the pixels sampled, not the lines.
Reviewed: 2026-12-22 -- accepted

## D-002 -- 2026-12-22 -- proposal -- accepted
What: a line that is not finite, or whose region reaches beyond 2^24 pixels from the origin, is refused with an error instead of being described.
Why: should such a line give a descriptor as `FdcLBD` does? There the result is undefined, so the CPU and the GPU could not agree on it, and real detectors give no such line.
Reviewed: 2026-12-22 -- accepted

## D-003 -- 2026-12-22 -- proposal -- accepted
What: the GPU kernel carries over the algorithm of `FeatureDescriptorLBD.hpp`, whose license origin `docs/LICENSES.md` lists as open, and that row names the new files too.
Why: should the kernel wait until the origin is settled? It adds no new source to the question: whatever the answer is for the CPU file holds for the kernel, and both would be replaced together.
Reviewed: 2026-12-22 -- accepted
