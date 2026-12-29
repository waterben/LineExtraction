# Line profile

The profile shows the values across the selected line, by default -5 to 5 pixels
from it. It shows how well the line sits on an edge.

```
  values
    │        /\
    │       /  \       a narrow peak at 0:
    │  ____/    \____  the line is on the edge
    └─────────────────  offset across the line
     -range   0   +range
```

- A sharp peak at 0 confirms a well placed edge.
- A broad or shifted peak means the line is a little off. Try
  [Optimize position](optimize-position.md).
- A flat or ragged profile suggests a false or weak line.
- Two peaks point to a neighboring edge.

The curve is the mean over the whole line, the band the deviation around it. The
profile reads the layer chosen under `shown`, the image at first.

## The full profile

Tick `full` for more:

| Value | Meaning |
|-------|---------|
| `range (px)` | half width across the line, in pixels |
| `per px` | offsets per pixel |
| `every (px)` | pixels between two samples along the line |
| `interpolation` | how values between pixels are read |

Below the cross profile are the values along the line, at offset 0. The slider
picks a position: its cross-section is drawn in red, and a red line in the image
marks the place. Where the red curve differs much from the mean, the edge changes
along the line, fading or crossing another one.

`auto fit` scales the plot to what it draws. Untick it to compare lines on one
scale, **Fit** scales anew.
