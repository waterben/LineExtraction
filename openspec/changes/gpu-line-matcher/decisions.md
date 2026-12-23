# Decisions

## D-001 -- 2026-12-23 -- proposal -- defaulted
What: the switched matchers leave out `k` and `radius`, which the CPU matchers hand to `FmBruteForce`.
Why: should they be offered? Both are off by default and no caller in the repository sets them; `radius` equals the largest distance for stereo, and `k` needs a sorted list per line on the device. They can be added later without a change of the interface.

## D-002 -- 2026-12-23 -- proposal -- defaulted
What: the distances are computed by a function of this package on both backends, so a match can differ from `StereoLineMatcher`'s where two candidates agree up to the last bits of their distance.
Why: should the CPU path call the CPU class instead? OpenCV's norm sums in an order that depends on the processor, so no device code can equal it on every machine, and the two backends would disagree instead.

## D-003 -- 2026-12-23 -- proposal -- defaulted
What: an operation's own default threshold gives way to any `min_pixels` other than 76800, the library's default.
Why: should a caller be able to set exactly 76800 for the line filters? That needs an optional field, which changes a type C++, Python and the environment already use; a calibration does it today.
