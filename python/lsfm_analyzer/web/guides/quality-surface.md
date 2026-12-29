# Quality surface

The surface draws the mean gradient magnitude along the selected line for every
shift and rotation of it, around where it is. It is what
[Optimize position](optimize-position.md) climbs.

```
  gradient
    │        /\        the peak is the
    │       /  \       best position
    │  ____/    \____
    └─────────────────  shift, and rotation
                        on the second axis
```

- The white dot is the line as it is, the magenta one where `Optimize position`
  would move it with the same values.
- **One sharp peak** near the white dot: the line is well placed.
- **A flat surface:** a weak edge, nothing to follow.
- **A ridge:** the position is well defined one way and vague the other.
- **Several peaks:** nearby edges compete. Narrow the range.
- **A peak at the border:** widen the range.

## Values

| Value | Meaning |
|-------|---------|
| `shift (px)`, `rotation (°)` | half width of each axis |
| `samples` | points along each axis |
| `line step` | pixels between two samples along the line |
| `source` | the Sobel magnitude, or the detector's layer `mag` |

`plot` chooses mesh, faces, points or no plot, and `axes` the frame. Drag to turn and
tilt. **Shift side** and **Rotation side** look from the side, **Reset view**
goes back.
