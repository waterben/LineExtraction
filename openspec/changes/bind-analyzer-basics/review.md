# Review

## 2026-12-26 -- fresh-context reviewer (task loop) -- 63442a14a9a92a54fe8636cf6e6367cedac32f93.. -- WP-003 Hand over lines and maps as arrays

- `fix`, low, `libs/lsd/python/README.md`: the section on the maps did not say that the layer `segment_map` of `LsdCC` and `LsdCP` labels its pixels otherwise, nor that `LsdEP.pattern_map()` covers edges without a segment. Both are stated now.
- `fix`, low, `libs/lsd/README.md`: the interface of `LdBase` did not list the named `imageData`, which a detector may override now. Added.

## 2026-12-26 -- fresh-context reviewer (task loop) -- 962e4592d2d627bc499b04202055ea91fd85b113.. -- WP-002 Describe parameters

- `fix`, low, `libs/lsd/python/src/lsd_binding.cpp`: the text of `edge_pattern_tolerance` gave the change that starts a new pattern, but a change of that size still fits the current one. Reworded.
- `fix`, low, `docs/internal/backlog.md`: the item on `FBW_PATAN` repeated the header, which contradicts the code. It is an item of its own now and says that both disagree.

## 2026-12-26 -- fresh-context reviewer (task loop) -- c414d9f4d19cd88f3ec352bd91208cb3ac743513.. -- WP-001 Detect without blocking Python

- `fix`, low, `libs/lsd/python/README.md`: the section on threads said that the next `detect` overwrites earlier results. The returned segments, lines and layers point into the detector's memory, so an old list can also point to freed memory. The README now says to finish with them, or to copy the numbers, before the next `detect`.
