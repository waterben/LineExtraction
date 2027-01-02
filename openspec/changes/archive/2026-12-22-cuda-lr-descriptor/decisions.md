# Decisions

## D-001 -- 2026-12-22 -- proposal -- defaulted
What: of the nine helpers of `GenericDescriptor.hpp` only `GchGradImgInterpolate` with its default parameters goes to the GPU, as the left-right descriptor the stereo and motion matchers use.
Why: should the others be repaired and moved too? Seven do not compile with the library's line type and the eighth has no user, so there is no CPU result to compare with and no caller that gains; they go to the backlog.

## D-002 -- 2026-12-22 -- proposal -- defaulted
What: a line that is not finite or reaches beyond 2^24 pixels from the origin, and a step that is not positive or gives more than 2^24 positions on a row, are refused with an error.
Why: should they give what `FdcGenericLR` gives? There the result is undefined, so the CPU and the GPU could not agree on it. `SwitchedLbd` refuses such lines too.
