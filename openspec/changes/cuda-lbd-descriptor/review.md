# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- ccfbdba.. -- WP-001 The CPU path of the switched LBD descriptor

Five findings, all `fix`, all fixed; no `decide`:

- `libs/gpu/src/lbd.cpp`: the bound on a region's reach accounts for a normal
  longer than one, but no test held it and no document said so. Two lines added
  to the test, the documents say it.
- `libs/gpu/README.md` said a result a caller kept does not change, while its
  example keeps a reference, which shows the next result. Reworded.
- `gpu/backend.hpp`, `gpu/calibration.hpp` and the README named image pixels and
  descriptor pairs as the only sizes. Sampled pixels added, with what the
  default threshold means for them.
- The spec refused empty images of another type without a line, the code and its
  test accept them. The spec says so now.
- A row that is not a number, for a line without a sample or a gradient, was not
  documented. It is now.
