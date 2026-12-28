# Review

## 2026-12-28 -- fresh-context reviewer (task loop) -- 6f9b43a.. -- WP-004 lsfm-contrib brings its detectors

- fix: a boolean in a preset or profile set any whole-number parameter. Only
  the switch `validate` takes one.
- fix: the README's list of contrib wrappers missed the SUSAN variant.
- decide: `third-party/contrib/README.md` still says in two places that the
  wheel and SUSAN's users are the old modules; the approval covered the table
  only. Asked.

## 2026-12-28 -- fresh-context reviewer (task loop) -- 916f3d2.. -- WP-003 The page shows them

No finding.

## 2026-12-27 -- fresh-context reviewer (task loop) -- a30bea6.. -- WP-002 The session and the server offer them

- fix: two packages declaring one detector name replaced each other in the
  order they were found. The first by object is taken and the other logged.

## 2026-12-27 -- fresh-context reviewer (task loop) -- 39388cd.. -- WP-001 The bindings have every MIT detector

- fix: the gradient mask of RCMG and RMG had no upper bound and could hang or
  exhaust memory. It is capped.
- fix: `segment_map()` of a variant was not empty before the first `detect`.
