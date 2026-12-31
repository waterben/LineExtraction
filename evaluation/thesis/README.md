# Thesis Evaluations

Programs that make the tables of the thesis: precision, noise robustness and runtime of the filters.

[← Back to Evaluation](../README.md)

## Programs

| Bazel Target | Default images | Result in `results/` |
|---|---|---|
| `eval_color_test_rcmg` | BSDS500 | `color_test_rcmg.csv`: edge pixels RCMG finds in color but not in gray |
| `eval_color_test_sobel` | BSDS500 | `color_test_sobel.csv`: the same for Sobel on the color channels |
| `eval_even_parameter` | `resources/circle.png` | Prints the kernel spacing that removes the DC part of the even filters |
| `eval_filter_results` | `resources/windmill.jpg` | `filter_results/`: response images of every filter |
| `eval_gradient_noise` | Middlebury | `noise_error.csv`: error of the response under noise |
| `eval_gradient_orientation` | drawn by the program | `gradient_orientation_box.csv`, `gradient_orientation_disk.csv` and the images in `orientation/` |
| `eval_gradient_profiling` | Middlebury | `gradient_profiling.csv`: runtime of the filters with large kernels |
| `eval_image_denoise` | Middlebury | `image_denoise.csv`: error and runtime of denoising, and the images in `denoise/` |
| `eval_phase_dc` | Middlebury | `phase_error.csv`: phase error against the size of the kernel |
| `eval_spe_precision` | drawn by the program | `spe/`: precision of the sub-pixel estimators |

## Building & Running

```bash
# On the default images
bazel run -c opt //evaluation/thesis:eval_gradient_noise

# On a folder with its subfolders, or on one image
bazel run -c opt //evaluation/thesis:eval_gradient_noise -- /path/to/images
```

The results go to `results/` in the directory you call `bazel run` from.

The thesis used the Middlebury images in quarter resolution. They are not part of the repository:

```bash
./tools/scripts/setup_mdb_dataset.sh --resolution Q
```

Without them the programs run on the validation images of BSDS500, which Bazel downloads. The numbers then differ
from the thesis.

Most programs run for minutes on their default images, and `eval_image_denoise` and `eval_gradient_orientation` write
thousands of images. Start with one image to see what a program does.

## Stored Tables

[`tables`](tables) holds the tables of the last run, the thesis' values and, in `first-version`, the color tables of
the programs as first committed (`tools/scripts/color_test_first_version.sh` makes them);
[Tables of the Thesis](../../docs/results/thesis-tables.md) compares them.

## See Also

- [Thesis examples](../../examples/thesis/README.md) — The figures of the thesis
- [Performance](../performance/README.md) — The performance benchmarks
