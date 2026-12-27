# Review

## 2026-12-27 -- fresh-context reviewer (task loop) -- c406798.. -- WP-003 The page edits lines and runs tools

- fix: moving stayed possible while an undo or a tool run was unanswered, so a
  move could reach another line. The controls wait for the answer now.
- fix: another view's edit left a pending move and its preview standing. The
  move is dropped where its line changed.
- Left as it is: a Keep sent before a second view's page has heard of a new
  detection moves the line of the same number; Undo takes it back.

## 2026-12-27 -- fresh-context reviewer (task loop) -- 5d5669f.. -- WP-002 Tools plug into a session

- fix: a tool could return a normal that does not belong to its end points, and
  a later move then rebuilt another line from it. Such a normal is refused.
- fix: the normal of a line of end points was computed in NumPy. It comes from
  the library's segment.

## 2026-12-27 -- fresh-context reviewer (task loop) -- cf5f30c.. -- WP-001 Lines are changed in steps

- fix: `refresh()` and the README said that a step made from Python shows after
  `refresh()`, which the view does not do yet. Both say what it does now; the
  page task changes the view and the text together.
- decide: the ends of a move followed the direction of the normal, so a flipped
  line reversed them. They now move from the first point towards the second
  (D-003).
- For the page: a second view drops its selection on `sync()` although the
  widget keeps it. Carried into the page task.
