---
question: Do the programs of the thesis still give its tables of errors and precision?
answer: The sub-pixel, gradient orientation, phase and denoising tables come out as in the thesis but for a few values. The information gain of color over gray edges is 0.3 to 2.1 points lower.
measured: 2026-12-29
machine: any
data: Synthetic pictures, BSDS500 (500 images) and the left image of 27 Middlebury v3 scenes at quarter resolution
program: evaluation/python/tools/table_diff.py
---
# Tables of the Thesis

The programs in [`evaluation/thesis`](../../evaluation/thesis/README.md) make the
thesis' tables of errors. They ran again, and their tables are stored in
[`evaluation/thesis/tables`](../../evaluation/thesis/tables), beside the thesis'
values where a table has a counterpart.

The box variant of the gradient orientation test first came out wrong, about
0.80 rad for nearly every method without noise. `RotateOperator` did not rotate its
image, while the program turned the true directions. With that fixed, the table
matches the thesis.

## Results

| Table | Program | Against the thesis |
|---|---|---|
| Sub-pixel estimators, Sobel 3 (`spe_precision_S3.csv`) | `eval_spe_precision` | all 204 values identical |
| Sub-pixel estimators, Laplace 3 (`spe_precision_L3.csv`) | `eval_spe_precision` | all 84 values that both have are identical |
| Gradient orientation, box | `eval_gradient_orientation` | all 144 values within 0.01 rad, largest 0.003 |
| Gradient orientation, disk | `eval_gradient_orientation` | 140 of 144 values within 0.01 rad, largest 0.111 (RMG 3x3) |
| Phase error | `eval_phase_dc` | 8 of 9 kernel sizes within 0.001, largest 0.002 |
| Denoising error | `eval_image_denoise` | all 105 values within 0.005 |
| Information gain of color, Canny | `eval_color_test_sobel` | 0.5 to 2.1 points lower |
| Information gain of color, RCMG | `eval_color_test_rcmg` | 0.3 to 1.8 points lower |

The four values of the disk that differ are of `Susan (3x3)` and the color
morphological gradients. Not compared: the response under noise
(`noise_error.csv`, the program runs one of its methods), the run times of the large
kernels (`gradient_profiling.csv`), the best estimator per edge response
(`spe_precision_best.csv`), the kernel spacings (`even_parameter.txt`) and the
response pictures of `eval_filter_results`. The thesis' column "DC Fix" of the
phase table has no program. The run times in `image_denoise.csv` and
`gradient_profiling.csv` are of the machine of the
[run times](thesis-runtime.md).

## Reading

The errors of the methods are those of the thesis. The lower gain of the color edges
does not come from a change of the library since the release submitted with the
thesis: that release's Canny program and headers, tag
`pre-release-0.1.0-submission-2025-08-05`, built with today's OpenCV, give today's
twelve values to the last digit. The train, test and validation parts of BSDS500,
and train with validation, do not give the thesis' values either.

The color morphological gradient was checked on 2026-12-30 with the release's
`rcmg.hpp` in today's program. Its values are within 0.45 points of today's and 0.3 to
1.8 points below the thesis', so the gradient as released does not give the thesis'
values either.

Neither does the oldest code in the repository. The two programs as committed in January
2019 (`91fc04ae`), with the headers of that commit, were built against today's OpenCV on
2026-12-31. The Canny program gives today's twelve values to the last digit. The color
morphological gradient gives values within 0.4 points of today's and 0.3 to 1.7 points
below the thesis'
([tables](../../evaluation/thesis/tables/first-version/color_test_rcmg.csv)). Those
programs read the images of one folder, `images/BSDS500`, without its subfolders; which
images it held is not recorded.

The programs make the gray image with `COLOR_RGB2GRAY` from a BGR image, which swaps
the weights of red and blue, as the release did. With the right order, with the gain
averaged per image instead of over all pixels, or on the Middlebury images instead of
BSDS500, the Canny program does not give the thesis' values either. The thesis' tables
were probably made with other images or with code older than the repository, neither of
which was reproduced. It is in the [backlog](../internal/backlog.md).

## How to reproduce

```bash
./tools/scripts/setup_mdb_dataset.sh --resolution Q
./tools/scripts/prepare_mdb_benchmark.sh
bazel run -c opt //evaluation/thesis:eval_spe_precision
bazel run -c opt //evaluation/thesis:eval_gradient_orientation
bazel run -c opt //evaluation/thesis:eval_color_test_sobel
bazel run -c opt //evaluation/thesis:eval_color_test_rcmg
# the color gradient as it was in the thesis release
git show pre-release-0.1.0-submission-2025-08-05:include/imgproc/rcmg.hpp \
  > libs/imgproc/include/imgproc/rcmg.hpp
bazel run -c opt //evaluation/thesis:eval_color_test_rcmg
git checkout libs/imgproc/include/imgproc/rcmg.hpp
# the color tests as first committed, on all 500 images of BSDS500
./tools/scripts/color_test_first_version.sh
for name in eval_phase_dc eval_image_denoise eval_gradient_noise eval_gradient_profiling; do
  bazel run -c opt //evaluation/thesis:$name -- "$PWD/resources/datasets/MDB/MiddEval3-Q"
done
# one comparison per table; the two color tables name a row by four columns
bazel run //evaluation/python:table_diff -- \
  evaluation/thesis/tables/thesis/gradient_orientation_box.csv \
  evaluation/thesis/tables/2026-12-29/gradient_orientation_box.csv
bazel run //evaluation/python:table_diff -- --keys 4 --within 0.5 \
  evaluation/thesis/tables/thesis/color_test_sobel.csv \
  evaluation/thesis/tables/2026-12-29/color_test_sobel.csv
```

The programs write to `results/` in the folder they are started from. The color,
noise, phase, disk and sub-pixel tables came out the same on the ZBook and on a
second machine; the box table is from the second.

The tables above were made while Bazel built OpenCV without its SIMD code. With
that [fixed](thesis-runtime.md#what-the-fix-of-the-opencv-build-changed), the color,
orientation, sub-pixel and denoising errors came out the same on the second machine,
and the phase errors moved by up to 0.002
([table](../../evaluation/thesis/tables/2026-12-30/phase_error.csv)), still within
0.002 of the thesis.
