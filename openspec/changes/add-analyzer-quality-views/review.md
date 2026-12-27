# Review

## 2026-12-27 -- fresh-context reviewer (task loop) -- 720a87d.. -- WP-001 The libraries sample quality, arrows and points

- fix: one infinite gradient value spoiled every arrow. A block without a
  finite mean gradient has no arrow.
- fix: the surface's sample positions were computed in `int` and could
  overflow. They are computed in double.
