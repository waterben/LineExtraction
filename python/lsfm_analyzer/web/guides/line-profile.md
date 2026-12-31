# Line profile

<!-- help:include ../../../../resources/help/line-profile.md -->

The profile reads the layer chosen under `shown`, the image at first.
[Optimize position](optimize-position.md) moves a line that is off.

## The full profile

Tick `full` for more:

| Value | Meaning |
|-------|---------|
| `range (px)` | half width across the line, in pixels |
| `per px` | offsets per pixel |
| `every (px)` | pixels between two samples along the line |
| `interpolation` | how values between pixels are read |

Below the cross profile are the values along the line, at offset 0. The slider
picks the position of the red curve, and a red line in the image marks the place.

`auto fit` scales the plot to what it draws. Untick it to compare lines on one
scale, **Fit** scales anew.
