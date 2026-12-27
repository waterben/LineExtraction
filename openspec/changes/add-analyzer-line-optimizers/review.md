# Review

## 2026-12-27 -- fresh-context reviewer (task loop) -- 5e20a07.. -- WP-001 The library measures and joins lines

- fix: the search grid could leave out a mergeable pair where rounding spread
  one end over four cell columns. It holds four per end and compares all lines
  beyond that.
- fix: the binding package's README did not list the two new functions.
