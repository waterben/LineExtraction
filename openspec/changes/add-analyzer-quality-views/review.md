# Review

## 2026-12-27 -- fresh-context reviewer (task loop) -- 241e66f.. -- WP-002 The session answers them

- fix (raised as decide): a surface of a very long line had no bound on the
  pixels it reads. It is refused above a thousand million.

## 2026-12-27 -- fresh-context reviewer (task loop) -- 720a87d.. -- WP-001 The libraries sample quality, arrows and points

- fix: one infinite gradient value spoiled every arrow. A block without a
  finite mean gradient has no arrow.
- fix: the surface's sample positions were computed in `int` and could
  overflow. They are computed in double.
