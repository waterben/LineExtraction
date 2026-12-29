---
question: How accurate are the 3D lines MultiviewStereo makes from several views?
answer: With 0.5 px of noise on the end points, the median line lies 0.16 % of the camera distance off its true line with two views 60° apart, and 0.10 % with nine views across the same angle. The angle between the views matters more than their number.
measured: 2026-12-29
machine: any
data: The synthetic church scene of lsfm.synthetic, eight arcs of 60° of cameras around it
program: evaluation/python/tools/multiview_report.py
---
# Multiview Line Triangulation Report

[`MultiviewStereo`](../concepts/multiview-lines.md) builds a 3D line from its segments in
two or more views. The camera poses are the true ones, so the errors come from the
segments alone.

## Results

The cameras stand on a circle 12 units from the middle of the scene, at 640x480 with a
focal length of 500 px. There, 1 px is 0.2 % of the camera distance. **Lines** counts
the lines of the eight arcs that every one of nine cameras of an arc sees.

- **Error** is the mean distance of the two true end points from the reconstructed line,
  in percent of the camera distance.
- **Angle** is between the reconstructed and the true direction.

### More views across 60 degrees

The observations are the true projections with Gaussian noise on each coordinate of the
end points, 50 draws per line.

| Noise | Views | Lines | Median error | 90th percentile | Median angle |
|---|---|---:|---:|---:|---:|
| 0.25 px | 2 | 101 | 0.079 % | 0.315 % | 0.301° |
| 0.25 px | 3 | 101 | 0.073 % | 0.263 % | 0.270° |
| 0.25 px | 5 | 101 | 0.061 % | 0.240 % | 0.225° |
| 0.25 px | 9 | 101 | 0.051 % | 0.212 % | 0.187° |
| 0.5 px | 2 | 101 | 0.158 % | 0.626 % | 0.600° |
| 0.5 px | 3 | 101 | 0.147 % | 0.525 % | 0.541° |
| 0.5 px | 5 | 101 | 0.123 % | 0.488 % | 0.451° |
| 0.5 px | 9 | 101 | 0.102 % | 0.431 % | 0.376° |
| 1.0 px | 2 | 101 | 0.315 % | 1.250 % | 1.199° |
| 1.0 px | 3 | 101 | 0.294 % | 1.059 % | 1.083° |
| 1.0 px | 5 | 101 | 0.246 % | 0.983 % | 0.903° |
| 1.0 px | 9 | 101 | 0.203 % | 0.893 % | 0.757° |

### Two views at different angles

| Noise | Angle | Lines | Median error | 90th percentile | Median angle |
|---|---|---:|---:|---:|---:|
| 0.5 px | 15° | 101 | 0.521 % | 2.994 % | 1.893° |
| 0.5 px | 30° | 101 | 0.269 % | 1.493 % | 0.990° |
| 0.5 px | 60° | 101 | 0.158 % | 0.626 % | 0.600° |

### Detected segments of rendered pictures

`LsdCC` with its defaults detects the segments on textured pictures of the scene. Each
view gives a line the longest segment on its true projection, so the matching is perfect.
Only lines found in all nine views of their arc count.

| Detector | Views | Lines | Median error | 90th percentile | Median angle |
|---|---|---:|---:|---:|---:|
| LsdCC | 2 | 75 | 0.247 % | 0.839 % | 0.878° |
| LsdCC | 3 | 75 | 0.241 % | 0.725 % | 0.790° |
| LsdCC | 5 | 75 | 0.202 % | 0.670 % | 0.620° |
| LsdCC | 9 | 75 | 0.199 % | 0.602 % | 0.493° |

## Reading

- The error grows in proportion to the noise.
- Nine views in place of two make the median error about a third smaller, when they span
  the same angle. Halving the angle between two views about doubles it, and at 15° one
  line in ten is off by 3 % or more.
- With detected segments the errors are those of 0.5 to 1 px of noise on the true end
  points.

The scene is synthetic, the poses are exact and no match is wrong. On photos, errors of
the poses and of the matches come on top.

## How to reproduce

```bash
bazel run -c opt //evaluation/python:multiview_report
```
