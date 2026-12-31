---
question: What did the fix of the sub-pixel offsets of integer magnitudes change, and why does non-local means denoise the color channels together?
answer: The mean offset error of a step edge falls from 0.247 px to 0.007 px with the quadratic estimator. On color photos OpenCV's color variant removed about 2 dB less noise than filtering the channels together at the same strength, so the operator keeps the latter.
measured: 2026-12-31
machine: any
data: Step edges made by the program, and every tenth York Urban photo, 11 in all
program: evaluation/changes/src/header_defects_eval.cpp
---
# Header Defects Report

Reading the headers for their documentation turned up defects, fixed in
[197](https://github.com/waterben/LineExtraction/pull/197). Two questions among them have
numbers.

**Sub-pixel offsets.** `QuadraticEstimate` and `SobelEstimate` divided two integers when
the magnitude was an integer, so the offset lost its fraction. A vertical step edge is
placed at 99 positions within one pixel, and the offset is estimated from the integer
magnitudes of the default gradient. The error is the mean distance from the true
position.

**Color denoising.** `FastNlMeansOperator` meant to hand a color image to
`cv::fastNlMeansDenoisingColored`, which splits brightness from color, but its test
asked for the depth of the image and not for its channels, so every 8-bit image went to
`cv::fastNlMeansDenoising`. Gaussian noise is
added to color photos, and both functions remove it with the same strength `h`. The PSNR
against the photo without noise says which one comes closer to it.

## Results

| Estimator, integer magnitudes | Error before, px | Error now, px |
|---|---:|---:|
| `QuadraticEstimate`, the default | 0.247 | 0.007 |
| `SobelEstimate` | 0.247 | 0.114 |

Mean PSNR in dB, the strength `h` equal to the noise, as the operator is used:

| Noise, gray values | Noisy | Channels together | Brightness and color |
|---:|---:|---:|---:|
| 10 | 28.24 | 33.12 | 31.06 |
| 20 | 22.35 | 29.22 | 26.55 |
| 30 | 18.99 | 26.59 | 24.28 |

And the best of five strengths for each, from 0.3 to 1.5 times the noise:

| Noise, gray values | Channels together | Brightness and color |
|---:|---:|---:|
| 10 | 33.12 | 32.26 |
| 20 | 29.22 | 27.85 |
| 30 | 26.59 | 25.61 |

## Reading

- An integer magnitude now gives the fraction of a pixel. The detectors keep their
  results: their default estimator gives whole pixels.
- The operator denoises a color image as it did before, and the test of the depth is
  gone.
- At low strengths the color variant is ahead, since the channels together then hardly
  filter at all. PSNR says nothing about how the colors look.

## Other fixes

These change no measured figure. A call crashed, read past a table or did not compile,
or it gave a wrong value on a path that no program of the repository and no default
detector takes: `Line::world2line(point)`, two constructors of `CameraCV`, `EMap8` with edge
linking, `ExtSplitCheck` on a part of a larger image, `EsdSimple` at the image border,
descriptor matrices of another type, and the settings of a copied or assigned object.

## How to reproduce

`./tools/scripts/setup_york_urban_lines.sh` downloads the photos. The data has no license
of its own; the script says what to cite.

```bash
bazel run -c opt //evaluation/changes:header_defects_eval -- $PWD/resources/datasets/YorkUrban/images
```

The errors before are those of the same program against the library before the fixes:

```bash
./tools/scripts/benchmark_at_commit.sh c35ba98 //evaluation/changes:header_defects_eval
```
