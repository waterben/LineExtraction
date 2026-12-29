# Detector and parameters

A line segment detector turns the edges of the prepared image into straight
segments.

## Preprocessing

It is applied to the loaded image before the detector sees it.

| Value | Meaning |
|-------|---------|
| `scale` | factor on width and height, 1 for none |
| `noise` | sigma of added Gaussian noise, in gray values |
| `blur` | sigma of a Gaussian blur, in pixels |
| `scaling` | how a scaled image is resampled |

## Detectors

| Name | How it finds lines |
|------|--------------------|
| `LsdEL` | thins the Sobel edges, links them into chains and splits these into lines |
| `LsdED` | as `LsdEL`, with the edges drawn from anchor points |
| `LsdES` | as `LsdEL`, with a simpler edge drawing |
| `LsdEP` | as `LsdEL`, following edge patterns |
| `LsdCC` | connected components of the edge pixels; fast and good for general use |
| `LsdCP` | follows patterns over the edge pixels; copes with broken edges |
| `LsdBurns` | the algorithm of Burns et al., on buckets of gradient directions |
| `LsdFBW` | a faster variant of Burns |
| `LsdHough`, `LsdHoughP` | the standard and the probabilistic Hough transform on the edge map |

`LsdEL` also runs on other edges than the Sobel gradient's:

- `QFSt`, `SQ`, `SQF` and `SQLGF` are quadrature filters. `Odd` finds step edges,
  `Even` finds thin lines at their zero crossings.
- `PCLG`, `PCSQ`, `PCLSq` and `PCLSqf` use phase congruency.
- `RMG` and `RCMG` use the color gradient. `RCMG` needs a color image.

Installed packages can add detectors.

## Presets and parameters

Presets were tuned on photos with every line marked:

- `fast`: clean results, few false lines.
- `balanced`: the best compromise of finding lines and not inventing them.
- `accurate`: finds most lines, among them short and false ones.

A preset is a starting point. Hover over a parameter to read what it does, and
change one at a time to see its effect. **Reset parameters** goes back to the
detector's own values.

For a coarser way to tune, open [Profile](profile-sliders.md). The layers under
`shown` help to see why a line is found or missed.
