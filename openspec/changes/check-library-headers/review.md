# Review

## 2026-12-23 -- fresh-context reviewer (task loop) -- 464492b.. -- WP-001, WP-002 and WP-003

Reviewed by a fresh opus agent, read-only, over the three work packages
together. It found no change of a value a filter, detector, descriptor or
matcher computes.

- Critical: `doc-comments-baseline.txt` still listed the five headers that parse
  now. Fixed, with the 46 comments the check could see for the first time.
- `segment_sampler.hpp` gave the last point twice for a distance of 1 and for a
  single point. Fixed: `test_segment_sampler.cpp::SamplesEveryPointOnce`.
- `segment_sampler.hpp` divided by a distance of 0 and never returned with a
  negative error distance. Fixed: the setters raise both to the smallest value,
  `test_segment_sampler.cpp::OptionsOutOfRangeAreRaisedToTheSmallestValue`.
- A closed ring whose last point is its first counts as straight. Documented, as
  the header never worked before and nothing uses it.
- `libs/lfd/tests/.clang-tidy` switches the check of virtual calls off for every
  test there. Kept: clang-tidy has no smaller unit than a directory for it, and
  the bindings still cover the descriptor creators but `FdcMotion` and
  `FdcOpenCVLBD`. The proposal says so now.
- The proposal said a setter reaches a derived class everywhere. That holds where
  the repository has such a class. Corrected.
- `_vendored()` is true for a fetched dependency too. Harmless; its docstring says
  so now.
