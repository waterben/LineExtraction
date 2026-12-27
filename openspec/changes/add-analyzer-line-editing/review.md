# Review

## 2026-12-27 -- fresh-context reviewer (task loop) -- cf5f30c.. -- WP-001 Lines are changed in steps

- fix: `refresh()` and the README said that a step made from Python shows after
  `refresh()`, which the view does not do yet. Both say what it does now; the
  page task changes the view and the text together.
- decide: the ends of a move followed the direction of the normal, so a flipped
  line reversed them. They now move from the first point towards the second
  (D-003).
- For the page: a second view drops its selection on `sync()` although the
  widget keeps it. Carried into the page task.
