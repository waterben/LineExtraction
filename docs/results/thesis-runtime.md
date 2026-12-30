---
question: How long do the algorithms of the thesis take today, on the thesis' ZBook, and why are some slower?
answer: Most methods take about as long as then or less. The splits, the line fits and the binomial NFA take longer, mostly because of fixes and since -ffast-math is gone. The CPU convolution of 3 taps and the CUDA FFT on large images are slower for an unknown reason.
measured: 2026-12-30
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

A value is the mean of the images' means, in ms, and an image's mean is over 3
runs. The thesis states no number of runs. All values are in
[`runtime-per-dataset.csv`](../../evaluation/performance/tables/zbook-2026-12-30/runtime-per-dataset.csv),
those of the thesis in
[`thesis-runtime.csv`](../../evaluation/performance/tables/thesis-runtime.csv).

## Results

**Now / thesis** is the median over the methods of a benchmark of the ratio of the
two times, itself the median over the four data sets. Above 1 is slower today.

| Benchmark | Methods | Median now / thesis | Least | Most |
|---|---:|---:|---:|---:|
| Gradient | 28 | 0.52 | 0.09 | 1.19 |
| GPU Conv | 12 | 1.06 | 0.80 | 1.33 |
| GPU FFT | 3 | 50.93 | 0.94 | 115.20 |
| Segment | 6 | 0.95 | 0.91 | 1.01 |
| SegEval | 3 | 1.50 | 0.84 | 1.52 |
| Line fit | 4 | 1.47 | 0.58 | 1.92 |
| Split | 16 | 1.24 | 1.15 | 7.50 |
| LSD | 19 | 0.99 | 0.63 | 1.18 |

The thesis' rows with OpenCL have no value, since this OpenCV is built without it,
and its row `LSD EL NFA` has no benchmark. Its row `PC` is set beside `PC LGF`,
which is an assumption.

The methods whose ratio is below 0.75 or above 1.33, in ms, as thesis → now:

| Benchmark | Method | BSDS500 thesis → now | MDB-Q thesis → now | MDB-H thesis → now | MDB-F thesis → now |
|---|---|---:|---:|---:|---:|
| Gradient | Roberts (2x2) | 0.757 → 0.240 | 1.112 → 0.595 | 4.045 → 2.069 | 15.500 → 12.832 |
| Gradient | Prewitt (3x3) | 0.560 → 0.215 | 0.824 → 0.477 | 2.950 → 1.994 | 11.530 → 9.452 |
| Gradient | Scharr (3x3) | 0.437 → 0.211 | 0.764 → 0.506 | 2.944 → 2.004 | 11.510 → 9.546 |
| Gradient | Sobel (3x3) | 0.354 → 0.198 | 0.664 → 0.441 | 2.631 → 1.768 | 10.461 → 8.952 |
| Gradient | Sobel (5x5) | 1.111 → 0.595 | 2.202 → 1.372 | 8.686 → 5.380 | 34.574 → 23.233 |
| Gradient | Sobel (7x7) | 1.680 → 0.310 | 3.366 → 0.749 | 13.357 → 3.066 | 52.521 → 12.829 |
| Gradient | Sobel (9x9) | 2.391 → 0.351 | 4.707 → 0.893 | 18.547 → 3.624 | 71.819 → 14.284 |
| Gradient | Gauss (3x3) | 0.861 → 0.165 | 1.786 → 0.374 | 7.371 → 1.320 | 28.706 → 10.472 |
| Gradient | Gauss (5x5) | 1.278 → 0.220 | 2.582 → 0.523 | 10.241 → 1.957 | 40.923 → 12.905 |
| Gradient | Gauss (7x7) | 1.753 → 0.265 | 3.433 → 0.632 | 13.923 → 2.573 | 55.302 → 13.806 |
| Gradient | Gauss (9x9) | 2.137 → 0.304 | 4.285 → 0.776 | 17.339 → 3.069 | 69.031 → 14.450 |
| Gradient | QF_StG (3x3) | 12.220 → 2.847 | 35.117 → 11.639 | 141.703 → 51.608 | 574.034 → 235.681 |
| Gradient | QF_StG (5x5) | 13.524 → 2.976 | 37.830 → 11.931 | 152.428 → 53.083 | 614.626 → 244.210 |
| Gradient | QF_StG (7x7) | 15.103 → 3.163 | 40.985 → 12.180 | 165.224 → 55.048 | 665.408 → 250.995 |
| Gradient | QF_StG (9x9) | 16.555 → 3.298 | 43.926 → 12.708 | 177.610 → 56.040 | 713.872 → 251.626 |
| Gradient | SQF PO (3x3) | 2.465 → 1.283 | 5.173 → 2.639 | 20.636 → 10.963 | 82.108 → 44.779 |
| Gradient | SQF PO (5x5) | 6.615 → 3.304 | 13.719 → 7.121 | 54.606 → 29.447 | 217.830 → 119.256 |
| Gradient | SQF PO (7x7) | 13.143 → 6.604 | 27.146 → 14.478 | 108.212 → 58.479 | 431.838 → 240.281 |
| Gradient | PC ML | 323.536 → 148.993 | 1257.681 → 719.950 | 5540.054 → 3571.327 | 27748.375 → 17129.716 |
| Gradient | Susan (37) | 6.714 → 4.551 | 11.401 → 8.185 | 40.061 → 27.147 | 139.590 → 92.746 |
| Gradient | Susan (3x3) | 2.276 → 1.662 | 3.775 → 2.880 | 12.724 → 8.522 | 40.611 → 27.604 |
| Gradient | RMG (3x3) | 62.640 → 11.931 | 120.940 → 25.573 | 471.932 → 100.862 | 1764.982 → 380.903 |
| Gradient | RMG (5x5) | 527.752 → 41.789 | 1025.122 → 90.528 | 4006.871 → 366.143 | 15195.238 → 1411.340 |
| Gradient | RCMG (3x3) | 105.740 → 23.893 | 219.280 → 54.200 | 866.868 → 217.718 | 3350.292 → 851.800 |
| GPU FFT | FFT Cuda | 0.579 → 57.260 | 0.895 → 43.613 | 2.847 → 151.284 | 12.974 → 151.683 |
| GPU FFT | FFT Cuda NT | 0.328 → 56.300 | 0.430 → 42.265 | 1.122 → 148.228 | 3.085 → 138.544 |
| SegEval | NFA Binom | 0.951 → 1.435 | 1.407 → 2.097 | 5.346 → 8.298 | 20.092 → 27.028 |
| SegEval | NFA Binom2 | 1.024 → 1.493 | 1.444 → 2.232 | 5.214 → 8.995 | 20.088 → 30.057 |
| Line fit | RegressionFit | 0.052 → 0.113 | 0.103 → 0.200 | 0.406 → 0.773 | 1.378 → 2.519 |
| Line fit | EigenFit | 0.055 → 0.111 | 0.107 → 0.189 | 0.419 → 0.799 | 1.438 → 2.750 |
| Line fit | EigenCVFit | 0.969 → 0.533 | 1.638 → 0.944 | 6.021 → 3.512 | 19.751 → 11.444 |
| Split | LSqr | 0.064 → 0.706 | 0.148 → 1.074 | 0.622 → 4.132 | 2.146 → 16.615 |
| Split | ALSqr | 0.188 → 1.010 | 0.812 → 3.158 | 3.223 → 12.578 | 10.786 → 44.840 |
| Split | PLSqr | 0.123 → 0.250 | 0.236 → 0.405 | 0.929 → 1.688 | 3.412 → 6.420 |
| Split | PALSqr | 0.179 → 0.263 | 0.346 → 0.484 | 1.368 → 1.965 | 5.208 → 7.487 |
| LSD | Lsd HoughP | 25.308 → 15.479 | 46.590 → 27.854 | 160.392 → 104.411 | 515.052 → 391.090 |

`FFT Cuda` on this branch plans the transform again on every run. With the plan
kept between the runs, as the benchmark on the
[`cuda` branch](https://github.com/waterben/LineExtraction/blob/cuda/evaluation/performance/src/gpuFFT.cpp)
does, and measured on the same machine
([table](../../evaluation/performance/tables/zbook-2026-12-30/runtime-fft-plan-reuse.csv)):

| Method | BSDS500 | MDB-Q | MDB-H | MDB-F |
|---|---:|---:|---:|---:|
| FFT Cuda | 0.579 → 0.506 | 0.895 → 0.951 | 2.847 → 3.075 | 12.974 → 24.149 |
| FFT Cuda NT | 0.328 → 0.140 | 0.430 → 0.245 | 1.122 → 0.736 | 3.085 → 1.808 |

## Why some are slower

The causes of the fixes and of the compiler flag were checked on a second machine
with 4 cores and a few of the images, by putting one difference at a time back or
taking it away.

**Fixes: the methods now do work they skipped.**

- **Least-squares splits** (`LSqr`, `ALSqr`, `PLSqr`, `PALSqr`). The thesis' code
  computed the largest distance of a point from its line and dropped the result, so
  it never split for that distance
  ([133](https://github.com/waterben/LineExtraction/pull/133)). With those
  statements put back and `-ffast-math`, `LSqr` takes a 7.5th of today's time,
  0.19 ms against 1.46, where the ZBook's now / thesis is 11 on BSDS500. `ALSqr`
  takes a 4th, against 5.4. The rest, up to 1.5 times, is not explained.
- **NFA Binom** and **Binom2**. A condition that was always true tested only the
  part behind a gap again, not the part in front
  ([133](https://github.com/waterben/LineExtraction/pull/133)). With it put back,
  `NFA Binom` takes 1.45 ms instead of 1.84.
- **Lsd Hough** takes 60 ms against 52 on BSDS500, and finds more of each line: it
  searched for edges along the wrong direction before
  ([83](https://github.com/waterben/LineExtraction/pull/83),
  [89](https://github.com/waterben/LineExtraction/pull/89)). On a filled rectangle
  the thesis release's detector covers 501 of the 960 edge pixels, today's 957.

**A compiler flag that was dropped.** `RegressionFit` and `EigenFit` run 1.4 to 1.7
times as fast with `-ffast-math`, which the library no longer uses, since it breaks
checks for NaN and infinity.

**Not explained.**

- **`Conv CPU 3`** takes 0.048 ms against 0.025 on BSDS500 and 0.060 against 0.043
  on the quarter-resolution Middlebury images; on the larger images and with 7 taps
  it matches the thesis. Threads are not the cause: with one thread it takes
  0.058 ms on BSDS500.
- **`FFT Cuda`** with the plan kept takes 24 ms against 13 on the full-resolution
  images. The transform itself is faster, 1.8 ms against 3.1 without the copies, so
  the time goes into the copy between the GPU and the host.

**GPU FFT** plans its transform on every run on this branch, see above.

The "Dir" methods of the non-maxima suppression, which the thesis' tables do not
list, scatter a lot between runs on this machine; read their means with care.

## What the fix of the OpenCV build changed

Until [181](https://github.com/waterben/LineExtraction/pull/181), Bazel compiled
OpenCV with `-Os`, and OpenCV never called the SSE4.1 and AVX2 code compiled with
it: the build wrote `cv_cpu_config.h` without any dispatched instruction set. Every
build of the library had this. The same ZBook measured both, before the fix
([table](../../evaluation/performance/tables/zbook-2026-12-29/runtime-per-dataset.csv),
10 runs, 3 on the GPU and for part of the gradients) and after it, in ms:

| Benchmark | Method | BSDS500 | MDB-Q | MDB-H | MDB-F |
|---|---|---:|---:|---:|---:|
| GPU Conv | Conv CPU 7 | 0.217 → 0.100 | 0.467 → 0.110 | 1.725 → 0.268 | 6.221 → 0.923 |
| GPU FFT | FFT CPU | 2.989 → 1.762 | 5.993 → 4.484 | 25.403 → 18.828 | 109.620 → 82.216 |
| Gradient | Sobel (7x7) | 1.430 → 0.310 | 3.261 → 0.749 | 12.672 → 3.066 | 51.658 → 12.829 |
| Gradient | Gauss (15x15) | 2.823 → 0.478 | 6.441 → 1.220 | 25.011 → 4.710 | 101.619 → 20.444 |
| Gradient | SQF PO (7x7) | 39.156 → 6.604 | 87.295 → 14.478 | 352.110 → 58.479 | 1385.035 → 240.281 |
| Gradient | PC LGF | 35.243 → 24.403 | 83.491 → 69.211 | 365.430 → 284.152 | 1557.154 → 1260.232 |
| LSD | Lsd HoughP | 27.751 → 15.479 | 48.617 → 27.854 | 174.960 → 104.411 | 600.500 → 391.090 |
| LSD | Lsd Hough | 79.745 → 59.868 | 155.479 → 118.197 | 571.416 → 432.395 | 2106.485 → 1671.930 |

The methods that spend their time outside OpenCV, such as the splits, the edge
segment detection and the line fits, did not change.

## How to reproduce

```bash
./tools/scripts/setup_mdb_dataset.sh
./tools/scripts/prepare_mdb_benchmark.sh
bazel build -c opt //evaluation/performance:eval_performance
# above 0, or OpenCV runs without its AVX2 code
nm -C bazel-bin/evaluation/performance/eval_performance | grep -c opt_AVX2
# one benchmark at a time on an idle machine; the CSV files land in results/performance
for name in Threshold NMS SPE "Line fit" Split Segment SegEval LSD Gradient; do
  echo q | bazel-bin/evaluation/performance/eval_performance -lp -r 3 -f "$name"
done
bazel run //evaluation/python:runtime_summary -- \
  summarize results/performance --out results/runtime-per-dataset.csv
bazel run //evaluation/python:runtime_summary -- compare \
  evaluation/performance/tables/thesis-runtime.csv results/runtime-per-dataset.csv
```

The GPU benchmarks, `-f "GPU Conv"` and `-f "GPU FFT"`, run in a build with
[CUDA](../BAZEL.md#cuda), here with `-r 3`.

For the thread check of `Conv CPU 3`, `OPENCV_FOR_THREADS_NUM=1` in the
environment limits OpenCV to one thread. The other checks edit the code: the split and NFA statements as the tag
`pre-release-0.1.0-submission-2025-08-05` has them, its headers for `LsdHough`, and
`--per_file_copt='^(?!external/).*@-O3,-ffast-math'` for the line fits and the
splits.
