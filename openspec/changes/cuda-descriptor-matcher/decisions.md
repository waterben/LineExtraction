# Decisions

## D-001 -- 2026-12-21 -- proposal -- open
What: the matcher asks the backend policy with the number of descriptor pairs as its size, so `min_pixels` and `LSFM_MIN_PIXELS` count pairs for matching until a calibration holds `match.l2.<size>`.
Why: should matching have a threshold of its own? Reusing the field adds no policy surface; the default of 4 000 000 pairs keeps small sets on the CPU, and the calibration replaces it per device.

## D-002 -- 2026-12-21 -- proposal -- open
What: a request for every candidate (`k` = 0) runs on the CPU in every mode.
Why: should the GPU also return full distance rows? The result is as large as the search, so the copy and the host sort dominate, and `cv::cuda`'s matcher has no such call that keeps the CPU's semantics.

## D-003 -- 2026-12-21 -- proposal -- open
What: no ratio test and no cross check in the matcher.
Why: the split said ratio and mutual-check results like `FmBruteForce`, which has neither; adding them would be new behavior without a CPU reference.
