---
question: How long do the algorithms of the thesis take today, on the thesis' ZBook, and why are some slower?
answer: Most methods take about as long as then. Where they take longer, fixes make them do work they skipped, -ffast-math is gone, or our build of OpenCV is defective, which slows the CPU convolution and the SQF filters.
measured: 2026-12-29
machine: HP ZBook Fury 15 G8, i7-11850H, 32 GB, RTX A3000 Laptop, Ubuntu 22.04, GCC 11.4, -c opt, OpenCV 4.12.0 without OpenCL, CUDA 12.9
data: BSDS500 (500 images) and the left image of 27 Middlebury v3 scenes at quarter, half and full resolution
program: evaluation/performance/src/main.cpp
---
# Run Times Against the Thesis

The tables of the thesis give the mean run time of one image for the gradient
filters, the convolution and FFT on CPU and GPU, edge segment detection, the NFA
tests, line fitting, the splitting of edge segments and the line segment
detectors. Here the same programs, [`eval_performance`](../../evaluation/performance/README.md),
ran again on the thesis' ZBook. The thesis measured its gradient filters on another
machine, though, an i5-3220M laptop with Windows 10, Visual Studio 2015 and
OpenCV 3, so the Gradient rows below compare two machines. Since the thesis the library moved to C++20,
dropped `-ffast-math`, fixed defects in the detectors and wrote the color
morphological gradients anew, and OpenCV is now built by Bazel.

A value is the mean of the images' means, in ms. An image's mean is over 10 runs,
and over 3 on the GPU and for part of the gradients: from the middle of the
half-resolution Middlebury images on, the run was switched to 3 to finish the same
day. The thesis states no number of runs. All values are in
[`runtime-per-dataset.csv`](../../evaluation/performance/tables/zbook-2026-12-29/runtime-per-dataset.csv),
those of the thesis in
[`thesis-runtime.csv`](../../evaluation/performance/tables/thesis-runtime.csv).

## Results

**Now / thesis** is the median over the methods of a benchmark of the ratio of the
two times, itself the median over the four data sets. Above 1 is slower today.

| Benchmark | Methods | Median now / thesis | Least | Most |
|---|---:|---:|---:|---:|
| Gradient | 28 | 0.87 | 0.09 | 3.21 |
| GPU Conv | 12 | 1.05 | 0.96 | 3.97 |
| GPU FFT | 3 | 50.81 | 1.27 | 115.70 |
| Segment | 6 | 0.91 | 0.88 | 0.96 |
| SegEval | 3 | 1.55 | 0.83 | 1.56 |
| Line fit | 4 | 1.50 | 0.67 | 1.92 |
| Split | 16 | 1.23 | 1.11 | 7.30 |
| LSD | 19 | 0.98 | 0.93 | 1.52 |

The thesis' rows with OpenCL have no value, since this OpenCV is built without it,
and its row `LSD EL NFA` has no benchmark. Its row `PC` is set beside `PC LGF`,
which is an assumption.

The methods whose ratio is below 0.75 or above 1.33, in ms, as thesis → now:

| Benchmark | Method | BSDS500 | MDB-Q | MDB-H | MDB-F |
|---|---|---:|---:|---:|---:|
| Gradient | Roberts (2x2) | 0.757 → 0.290 | 1.112 → 0.630 | 4.045 → 2.445 | 15.500 → 14.285 |
| Gradient | QF_StG (3x3) | 12.220 → 5.825 | 35.117 → 19.834 | 141.703 → 83.278 | 574.034 → 346.943 |
| Gradient | QF_StG (5x5) | 13.524 → 7.112 | 37.830 → 22.856 | 152.428 → 94.462 | 614.626 → 389.647 |
| Gradient | QF_StG (7x7) | 15.103 → 8.393 | 40.985 → 25.685 | 165.224 → 105.803 | 665.408 → 437.694 |
| Gradient | QF_StG (9x9) | 16.555 → 9.815 | 43.926 → 28.254 | 177.610 → 117.864 | 713.872 → 480.690 |
| Gradient | SQF PO (3x3) | 2.465 → 6.927 | 5.173 → 14.693 | 20.636 → 58.841 | 82.108 → 231.154 |
| Gradient | SQF PO (5x5) | 6.615 → 19.755 | 13.719 → 43.549 | 54.606 → 175.187 | 217.830 → 689.967 |
| Gradient | SQF PO (7x7) | 13.143 → 39.156 | 27.146 → 87.295 | 108.212 → 352.110 | 431.838 → 1385.035 |
| Gradient | SQF PO (9x9) | 8.966 → 11.535 | 14.774 → 20.274 | 54.327 → 80.479 | 208.536 → 309.532 |
| Gradient | PC ML | 323.536 → 152.367 | 1257.681 → 743.981 | 5540.054 → 3667.627 | 27748.375 → 17036.182 |
| Gradient | Susan (37) | 6.714 → 4.330 | 11.401 → 7.983 | 40.061 → 27.287 | 139.590 → 92.958 |
| Gradient | Susan (3x3) | 2.276 → 1.526 | 3.775 → 2.760 | 12.724 → 8.712 | 40.611 → 27.343 |
| Gradient | RMG (3x3) | 62.640 → 12.021 | 120.940 → 25.336 | 471.932 → 102.025 | 1764.982 → 380.911 |
| Gradient | RMG (5x5) | 527.752 → 41.896 | 1025.122 → 90.852 | 4006.871 → 361.196 | 15195.238 → 1419.577 |
| Gradient | RCMG (3x3) | 105.740 → 23.884 | 219.280 → 54.237 | 866.868 → 219.528 | 3350.292 → 846.883 |
| GPU Conv | Conv CPU 3 | 0.025 → 0.053 | 0.043 → 0.102 | 0.118 → 0.295 | 0.314 → 1.110 |
| GPU Conv | Conv CPU 7 | 0.098 → 0.217 | 0.148 → 0.467 | 0.382 → 1.725 | 0.824 → 6.221 |
| GPU Conv | Conv CPU 15 | 0.248 → 0.521 | 0.369 → 1.073 | 0.692 → 3.485 | 1.819 → 12.090 |
| GPU Conv | Conv CPU 31 | 0.851 → 1.483 | 1.076 → 2.627 | 1.694 → 7.609 | 4.415 → 24.204 |
| GPU FFT | FFT Cuda | 0.579 → 56.905 | 0.895 → 43.837 | 2.847 → 149.877 | 12.974 → 161.805 |
| GPU FFT | FFT Cuda NT | 0.328 → 55.721 | 0.430 → 42.481 | 1.122 → 148.781 | 3.085 → 137.811 |
| SegEval | NFA Binom | 0.951 → 1.487 | 1.407 → 2.178 | 5.346 → 8.499 | 20.092 → 28.043 |
| SegEval | NFA Binom2 | 1.024 → 1.543 | 1.444 → 2.314 | 5.214 → 8.992 | 20.088 → 29.914 |
| Line fit | RegressionFit | 0.052 → 0.105 | 0.103 → 0.196 | 0.406 → 0.785 | 1.378 → 2.571 |
| Line fit | EigenFit | 0.055 → 0.107 | 0.107 → 0.211 | 0.419 → 0.793 | 1.438 → 2.648 |
| Line fit | EigenCVFit | 0.969 → 0.626 | 1.638 → 1.098 | 6.021 → 4.012 | 19.751 → 13.399 |
| Split | LSqr | 0.064 → 0.672 | 0.148 → 1.019 | 0.622 → 4.076 | 2.146 → 16.566 |
| Split | ALSqr | 0.188 → 0.971 | 0.812 → 3.002 | 3.223 → 12.273 | 10.786 → 43.931 |
| Split | PLSqr | 0.123 → 0.242 | 0.236 → 0.402 | 0.929 → 1.658 | 3.412 → 6.296 |
| Split | PALSqr | 0.179 → 0.256 | 0.346 → 0.482 | 1.368 → 1.906 | 5.208 → 7.247 |
| LSD | Lsd Hough | 51.985 → 79.745 | 106.009 → 155.479 | 380.554 → 571.416 | 1359.215 → 2106.485 |

`FFT Cuda` on this branch plans the transform again on every run. With the plan
kept between the runs, as the benchmark on the
[`cuda` branch](https://github.com/waterben/LineExtraction/blob/cuda/evaluation/performance/src/gpuFFT.cpp)
does, and measured on the same machine
([table](../../evaluation/performance/tables/zbook-2026-12-29/runtime-fft-plan-reuse.csv)):

| Method | BSDS500 | MDB-Q | MDB-H | MDB-F |
|---|---:|---:|---:|---:|
| FFT Cuda | 0.579 → 0.487 | 0.895 → 0.890 | 2.847 → 3.027 | 12.974 → 25.842 |
| FFT Cuda NT | 0.328 → 0.140 | 0.430 → 0.245 | 1.122 → 0.742 | 3.085 → 1.802 |

## Why some are slower

The causes were checked on a second machine with 4 cores and a few of the images,
by putting one difference at a time back or taking it away.

**Fixes: the methods now do work they skipped.**

- **Least-squares splits** (`LSqr`, `ALSqr`, `PLSqr`, `PALSqr`). The thesis' code
  computed the largest distance of a point from its line and dropped the result, so
  it never split for that distance
  ([133](https://github.com/waterben/LineExtraction/pull/133)). With those
  statements put back, `LSqr` takes 0.11 ms instead of 0.81.
- **NFA Binom** and **Binom2**. A condition that was always true tested only the
  part behind a gap again, not the part in front
  ([133](https://github.com/waterben/LineExtraction/pull/133)). With it put back,
  `NFA Binom` takes 1.45 ms instead of 1.84.
- **Lsd Hough** searched for edges along the wrong direction and found less of each
  line ([83](https://github.com/waterben/LineExtraction/pull/83),
  [89](https://github.com/waterben/LineExtraction/pull/89)). On a filled rectangle
  the thesis release's detector, built with today's OpenCV, covers 501 of the 960
  edge pixels, today's 957. On the images it takes two thirds of today's time.

**A compiler flag that was dropped.** `RegressionFit` and `EigenFit` run 1.4 to 1.7
times as fast with `-ffast-math`, which the library no longer uses, since it breaks
checks for NaN and infinity.

**A defect of our build of OpenCV, not fixed yet.** Bazel compiles OpenCV with `-Os`,
and OpenCV never calls the SSE4.1 and AVX2 code that is compiled with it: the build
writes `cv_cpu_config.h` without any dispatched instruction set. That slows what runs
inside OpenCV, such as the CPU convolution and the SQF filters. With `-O3` and the
dispatched code switched on, the SQF filters of 3 to 7 taps ran 8 to 10 times as
fast as before and the convolution about 2 to 3 times. It is in the
[backlog](../internal/backlog.md).

**GPU FFT** plans its transform on every run on this branch, see above.

The "Dir" methods of the non-maxima suppression, which the thesis' tables do not
list, scatter a lot between runs on this machine; read their means with care.

## How to reproduce

```bash
./tools/scripts/setup_mdb_dataset.sh
./tools/scripts/prepare_mdb_benchmark.sh
bazel build -c opt //evaluation/performance:eval_performance
# one benchmark at a time on an idle machine; the CSV files land in results/performance
for name in Threshold NMS SPE "Line fit" Split Segment SegEval LSD Gradient; do
  echo q | bazel-bin/evaluation/performance/eval_performance -lp -f "$name"
done
bazel run //evaluation/python:runtime_summary -- \
  summarize results/performance --out results/runtime-per-dataset.csv
bazel run //evaluation/python:runtime_summary -- compare \
  evaluation/performance/tables/thesis-runtime.csv results/runtime-per-dataset.csv
```

The GPU benchmarks, `-f "GPU Conv"` and `-f "GPU FFT"`, run in a build with
[CUDA](../BAZEL.md#cuda), here with `-r 3`.

To see the defect of the OpenCV build, count the AVX2 functions in the program, which
gives 0, and build with OpenCV at `-O3`, which shows the part of `-Os`:

```bash
nm -C bazel-bin/evaluation/performance/eval_performance | grep -c opt_AVX2
bazel build -c opt '--per_file_copt=external/opencv.*@-O3' //evaluation/performance:eval_performance
```

The other checks edit the code: the split and NFA statements as the tag
`pre-release-0.1.0-submission-2025-08-05` has them, its headers for `LsdHough`, and
`--per_file_copt='^(?!external/).*@-O3,-ffast-math'` for the line fits.
