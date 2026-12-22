# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- 06d81f3.. -- WP-001 Give LsdCC and LsdCP one support range per segment

- `fix` `libs/lsd/include/lsd/lsd_cc.hpp`, `lsd_cp.hpp`: the ranges ran against their own segments, unlike those of every other `LsdExt` detector, and the test hid it. Fixed: `first()` is the start of the segment and `last()` its end; `LsdSupport.EverySegmentRunsFromTheFirstToTheLastOfItsSupport` checks it for all five detectors.
- `fix` `libs/lsd/include/lsd/lsd_cc_base.hpp`: a comment line longer than the format allows. Fixed.
