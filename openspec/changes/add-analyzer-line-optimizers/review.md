# Review

## 2026-12-27 -- fresh-context reviewer (task loop) -- WP-002.. -- WP-003 The page runs the tools and shows the difference

- fix: a repetition could be applied twice, and a partly failed one shortened
  what the next detection offered. It is offered once per detection and keeps
  the earlier tool steps.
- fix: other views were not told when a detection dropped steps but found the
  same lines.

## 2026-12-27 -- fresh-context reviewer (task loop) -- WP-001.. -- WP-002 The analyzer offers the three tools

- fix: the orientation measure dropped true edges of a detector whose normals
  do not follow the gradient. Both sides are scored and the larger counts.
- fix: a tool run that sent a selection it never read was not repeatable.
- fix: a repeated tool that changed nothing fell out of the recipe.
- fix: joining by gradient compared the threshold with a squared magnitude on
  some detectors. It reads the linear Sobel magnitude.
- fix: optimizing with no range recorded a step for rounding alone.

## 2026-12-27 -- fresh-context reviewer (task loop) -- 5e20a07.. -- WP-001 The library measures and joins lines

- fix: the search grid could leave out a mergeable pair where rounding spread
  one end over four cell columns. It holds four per end and compares all lines
  beyond that.
- fix: the binding package's README did not list the two new functions.
