---
question: What does reading all color channels gain over the gray image?
answer: Almost nothing on photos. With ColorSobelDerivative the F1 of four detectors rises by at most 0.004 on York Urban and at most 0.003 on Wireframe, and detection takes about 4 times as long.
measured: 2026-12-28
machine: 4 cores of an Intel Xeon at 2.1 GHz, built with -c opt, one thread
data: York Urban with every line marked (51 test photos), Wireframe (462 photos)
program: evaluation/changes/src/color_gradient_eval.cpp
---
# Color Gradient Report

`LsdCC`, `LsdCP`, `LsdEL` and `LsdEP` run with their "balanced" preset on the gray
image with `SobelDerivative`, and on the color image with `ColorSobelDerivative`. A
third run raises both thresholds on color until it returns as many lines as on gray.
The scores are those of the [detector scores](detector-scores.md): `CoverageMeasure`,
the mean over the photos.

## Results

York Urban, P / R / F1:

| Detector | Gray | Color | Lines per photo | ms per photo |
|---|---:|---:|---:|---:|
| LsdCC | 0.799 / 0.618 / 0.690 | 0.798 / 0.619 / 0.690 | 375 → 376 | 4.6 → 20.2 |
| LsdCP | 0.849 / 0.568 / 0.673 | 0.850 / 0.570 / 0.675 | 366 → 367 | 5.0 → 20.5 |
| LsdEL | 0.776 / 0.492 / 0.596 | 0.778 / 0.495 / 0.598 | 390 → 390 | 4.1 → 18.6 |
| LsdEP | 0.780 / 0.508 / 0.608 | 0.781 / 0.511 / 0.611 | 388 → 388 | 4.3 → 18.7 |

Raising the thresholds to the number of lines of gray takes a factor of 1.00 to 1.01
and gives the same values.

Wireframe, P / R / F1:

| Detector | Gray | Color | Lines per photo | ms per photo |
|---|---:|---:|---:|---:|
| LsdCC | 0.428 / 0.683 / 0.514 | 0.427 / 0.689 / 0.515 | 205 → 207 | 3.0 → 13.3 |
| LsdCP | 0.479 / 0.627 / 0.531 | 0.479 / 0.634 / 0.534 | 189 → 190 | 3.2 → 13.4 |
| LsdEL | 0.462 / 0.564 / 0.497 | 0.462 / 0.566 / 0.497 | 189 → 190 | 2.6 → 12.8 |
| LsdEP | 0.456 / 0.582 / 0.500 | 0.456 / 0.584 / 0.501 | 187 → 187 | 2.9 → 16.2 |

With as many lines as on gray: LsdCC 0.429 / 0.688 / 0.516, LsdCP 0.480 / 0.633 /
0.534, LsdEL 0.462 / 0.565 / 0.497, LsdEP 0.456 / 0.584 / 0.501. Wireframe leaves out
many lines, so its precision says little.

## Reading

- On photos, edges between two colors of the same brightness are rare, so the gray
  image holds nearly all lines. The thesis says the same about color information.
- Color pays where such edges matter: on a square whose color differs from the ground
  only in hue, `LsdCC` finds no line on gray and all four sides on color
  (`libs/lsd/tests/test_lsd_implementations.cpp`).

## How to reproduce

```bash
./tools/scripts/setup_york_urban_lines.sh
./tools/scripts/setup_wireframe.sh
bazel run -c opt //evaluation/changes:color_gradient_eval -- \
    --truth $PWD/resources/datasets/ground_truth/york_urban_lines_test_gt.csv \
    --images $PWD/resources/datasets/YorkUrban/images \
    --presets $PWD/resources/presets/lsd_presets.json
```

For Wireframe, give its annotation and its image folder.
