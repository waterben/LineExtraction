# Review

## 2026-12-27 -- fresh-context reviewer (task loop) -- c1df4ee.. -- WP-003 The page shows them

- fix: a refused surface request was sent again without end.
- fix: the cross-section stood still while its position was dragged faster
  than the answers came.
- fix: arrows stayed stale after another view's change while the image was not
  shown.
- fix: arrows of single pixels could be read only zoomed far in. The page
  starts with blocks of eight pixels.

## 2026-12-27 -- fresh-context reviewer (task loop) -- 241e66f.. -- WP-002 The session answers them

- fix (raised as decide): a surface of a very long line had no bound on the
  pixels it reads. It is refused above a thousand million.

## 2026-12-27 -- fresh-context reviewer (task loop) -- 720a87d.. -- WP-001 The libraries sample quality, arrows and points

- fix: one infinite gradient value spoiled every arrow. A block without a
  finite mean gradient has no arrow.
- fix: the surface's sample positions were computed in `int` and could
  overflow. They are computed in double.
