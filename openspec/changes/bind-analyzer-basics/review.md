# Review

## 2026-12-26 -- fresh-context reviewer (task loop) -- c414d9f4d19cd88f3ec352bd91208cb3ac743513.. -- WP-001 Detect without blocking Python

- `fix`, low, `libs/lsd/python/README.md`: the section on threads said that the next `detect` overwrites earlier results. The returned segments, lines and layers point into the detector's memory, so an old list can also point to freed memory. The README now says to finish with them, or to copy the numbers, before the next `detect`.
