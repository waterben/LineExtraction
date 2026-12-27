# Review

## 2026-12-27 -- fresh-context reviewer (task loop) -- 39388cd.. -- WP-001 The bindings have every MIT detector

- fix: the gradient mask of RCMG and RMG had no upper bound and could hang or
  exhaust memory. It is capped.
- fix: `segment_map()` of a variant was not empty before the first `detect`.
