## Reading the surface

The surface draws the mean gradient magnitude along a line for every shift and rotation of it, around where it is. Optimizing the position climbs this surface.

```
  gradient
    │        /\        the peak is the
    │       /  \       best position
    │  ____/    \____
    └─────────────────  shift, and rotation
                        on the second axis
```

- One sharp peak near the line's position: the line is well placed.
- A flat surface: a weak edge, nothing to follow.
- A ridge: the position is well defined one way and vague the other.
- Several peaks: nearby edges compete. Narrow the range.
- A peak at the border: widen the range.
