# Review

## 2026-12-28 -- fresh-context reviewer (task loop) -- 916f3d2.. -- WP-003 The page shows them

No finding.

## 2026-12-27 -- fresh-context reviewer (task loop) -- a30bea6.. -- WP-002 The session and the server offer them

- fix: two packages declaring one detector name replaced each other in the
  order they were found. The first by object is taken and the other logged.

## 2026-12-27 -- fresh-context reviewer (task loop) -- 39388cd.. -- WP-001 The bindings have every MIT detector

- fix: the gradient mask of RCMG and RMG had no upper bound and could hang or
  exhaust memory. It is capped.
- fix: `segment_map()` of a variant was not empty before the first `detect`.
