---
question: How long do the algorithms of the thesis take today, on the thesis' ZBook, and why are some slower?
answer: Built with the compiler flags of the thesis, nearly every method takes about as long as then or less. Only the least-squares splits take clearly longer, up to 6 times, because a fix makes them keep to their error limit. The machine, the compiler version and Bazel instead of CMake make no difference.
measured: 2026-12-30
machine: HP ZBook Fury 15 G8, i7-11850H, 32 GB, RTX A3000 Laptop, Ubuntu 22.04, GCC 11.4, OpenCV 4.12.0 without OpenCL, CUDA 12.9
data: BSDS500 (500 images) and the left images of Middlebury v3 at quarter, half and full resolution
program: evaluation/performance/src/main.cpp
---
# Run Times Against the Thesis

The tables of the thesis give the mean run time of one image for the gradient
filters, the convolution and FFT on CPU and GPU, edge segment detection, the NFA
tests, line fitting, the splitting of edge segments and the line segment
detectors. Here the same programs, [`eval_performance`](../../evaluation/performance/README.md),
ran again on the thesis' ZBook. The thesis measured its gradient filters on another
machine, though, an i5-3220M laptop with Windows 10, Visual Studio 2015 and
OpenCV 3, so the Gradient rows below compare two machines. Since the thesis the library
moved to C++20, fixed defects in the detectors and wrote the color morphological
gradients anew, and OpenCV is now built by Bazel.

The benchmarks ran in two rounds, since the first was built without the fast-math of the
thesis and timed more than the work ([why](#why-some-are-slower)):

| Benchmarks | Build | Runs | Middlebury scenes | Values |
|---|---|---:|---:|---|
| Split, Line fit, SegEval | `--config=release` | 10 | the thesis' 20 | [table](../../evaluation/performance/tables/zbook-2026-12-30-release/runtime-per-dataset.csv) |
| GPU Conv, GPU FFT | `--config=release` | 50 | the thesis' 20 | same table |
| Gradient, Segment, LSD | `-c opt`: `-O2`, no fast-math | 3 | all 27 | [table](../../evaluation/performance/tables/zbook-2026-12-30/runtime-per-dataset.csv) |

A value is the mean of the images' means, in ms. The thesis states 50 runs for its GPU
tables and no number for the others. Its values are in
[`thesis-runtime.csv`](../../evaluation/performance/tables/thesis-runtime.csv).

## Results

**Now / thesis** is the median over the methods of a benchmark of the ratio of the
two times, itself the median over the four data sets. Above 1 is slower today.

| Benchmark | Methods | Median now / thesis | Least | Most |
|---|---:|---:|---:|---:|
| Gradient | 28 | 0.52 | 0.09 | 1.19 |
| GPU Conv | 12 | 1.02 | 0.67 | 1.24 |
| GPU FFT | 3 | 0.90 | 0.60 | 0.97 |
| Segment | 6 | 0.95 | 0.91 | 1.01 |
| SegEval | 3 | 0.91 | 0.81 | 1.06 |
| Line fit | 4 | 1.02 | 0.50 | 1.10 |
| Split | 16 | 1.03 | 0.97 | 4.14 |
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
| GPU Conv | Conv CPU 7 | 0.098 → 0.059 | 0.148 → 0.097 | 0.382 → 0.264 | 0.824 → 0.888 |
| GPU FFT | FFT Cuda NT | 0.328 → 0.150 | 0.430 → 0.257 | 1.122 → 0.736 | 3.085 → 1.830 |
| Line fit | EigenCVFit | 0.969 → 0.487 | 1.638 → 0.819 | 6.021 → 3.001 | 19.751 → 9.745 |
| Split | LSqr | 0.064 → 0.374 | 0.148 → 0.564 | 0.622 → 2.418 | 2.146 → 9.407 |
| Split | ALSqr | 0.188 → 0.580 | 0.812 → 1.919 | 3.223 → 7.640 | 10.786 → 25.914 |
| Split | PLSqr | 0.123 → 0.178 | 0.236 → 0.300 | 0.929 → 1.250 | 3.412 → 4.623 |
| LSD | Lsd HoughP | 25.308 → 15.479 | 46.590 → 27.854 | 160.392 → 104.411 | 515.052 → 391.090 |

## Why some are slower

The thesis' release was built again on the ZBook as it was then, with CMake, g++ 10.5,
`-O3 -ffast-math -DNDEBUG`, OpenCV 4.7.0 and CUDA 11.5. It gives the thesis' times again,
so neither the machine nor its system is a cause. All in ms, 10 runs, BSDS500 / MDB-Q:

| Method | Thesis | `-O3 -ffast-math`, as released | `-O3` | `-O2` |
|---|---:|---:|---:|---:|
| LSqr | 0.064 / 0.148 | 0.068 / 0.146 | 0.086 / 0.179 | 0.093 / 0.191 |
| ALSqr | 0.188 / 0.812 | 0.189 / 0.817 | 0.310 / 1.486 | 0.325 / 1.634 |
| PLSqr | 0.123 / 0.236 | 0.125 / 0.232 | 0.173 / 0.282 | 0.168 / 0.301 |
| PALSqr | 0.179 / 0.346 | 0.180 / 0.343 | 0.257 / 0.482 | 0.264 / 0.528 |
| Ramer | 0.371 / 0.629 | 0.387 / 0.615 | 0.418 / 0.639 | 0.398 / 0.667 |
| RegressionFit | 0.052 / 0.103 | 0.060 / 0.113 | 0.090 / 0.172 | 0.102 / 0.195 |
| EigenFit | 0.055 / 0.107 | 0.061 / 0.117 | 0.091 / 0.181 | 0.105 / 0.194 |
| NFA Binom | 0.951 / 1.407 | 0.881 / 1.348 | 0.991 / 1.446 | 1.011 / 1.499 |

**Build tool and compiler: no difference.** The same thesis code, built by CMake and by
Bazel with the same compiler, flags and OpenCV, takes the same time. So does today's code
with g++ 10 and 11. The least-squares splits differ because of their fix, which
*with the fix* puts into the thesis' code:

| Method | Thesis code, CMake | Thesis code, Bazel | Thesis code with the fix | Today, release | Today, safe |
|---|---:|---:|---:|---:|---:|
| LSqr | 0.071 / 0.147 | 0.073 / 0.157 | 0.391 / 0.581 | 0.374 / 0.569 | 0.525 / 0.794 |
| ALSqr | 0.181 / 0.815 | 0.184 / 0.819 | 0.519 / 1.496 | 0.582 / 1.956 | 0.833 / 2.850 |
| PLSqr | 0.122 / 0.229 | 0.124 / 0.234 | 0.178 / 0.301 | 0.179 / 0.289 | 0.250 / 0.396 |
| PALSqr | 0.174 / 0.344 | 0.173 / 0.346 | 0.186 / 0.336 | 0.190 / 0.358 | 0.264 / 0.477 |
| Ramer | 0.390 / 0.626 | 0.386 / 0.618 | 0.381 / 0.615 | 0.381 / 0.637 | 0.442 / 0.763 |
| RegressionFit | 0.059 / 0.119 | 0.056 / 0.106 | has none | 0.057 / 0.102 | 0.105 / 0.196 |
| EigenFit | 0.060 / 0.112 | 0.059 / 0.117 | has none | 0.059 / 0.116 | 0.108 / 0.198 |
| NFA Binom | 0.889 / 1.317 | 0.877 / 1.294 | 1.280 / 1.760 | 0.912 / 1.322 | 0.908 / 1.315 |

These are means of two or three runs of the program, the other methods are in
[this table](../../evaluation/performance/tables/zbook-2026-12-30-release/runtime-per-build.csv).

**Compiler flags.** Fast-math makes the line fits and the least-squares splits 1.2 to 1.8
times as fast; `-O3` over `-O2` adds little. `--config=release` uses both
again. It keeps checks for NaN and infinity working, which costs nothing measurable on
the ZBook. `--config=safe` is the variant
with `-O2` and strict floating point ([Build Modes](../BAZEL.md#build-modes)).

**Fixes: the methods now do work they skipped.** Both are needed. The old and the new
code ran side by side on 100 images of BSDS500, on a 4-core cloud machine with `-O2`. The
splits are to keep every point within 1 px of its line:

| Method | Old → new, ms | Segments with a point over 2 px off | Farthest point | Segments per image |
|---|---:|---:|---:|---:|
| LSqr | 0.14 → 0.81 | 39.8 % → 0.01 % | 5.3 → 2.1 px | 1287 → 444 |
| ALSqr | 0.45 → 1.20 | 40.5 % → 0 % | 5.3 → 1.0 px | 1262 → 434 |
| PLSqr | 0.24 → 0.36 | 27 % → 0.04 % | 8.0 → 5.8 px | 855 → 341 |
| PALSqr | 0.26 → 0.37 | 27 % → 0.04 % | 8.0 → 5.8 px | 855 → 341 |

- **Least-squares splits.** The thesis' code computed the largest distance of a point from
  its line and dropped the result, so it never split for that distance
  ([133](https://github.com/waterben/LineExtraction/pull/133)). Now a line is searched for
  until it fits, which takes longer and gives fewer segments. The search now stops at the
  first point that is too far off, with the same segments: `LSqr` took 0.93 ms before
  that, `ALSqr` 1.31.
- **NFA Binom** and **Binom2**. A condition that was always true tested only the part
  behind a gap again, not the part in front
  ([133](https://github.com/waterben/LineExtraction/pull/133)). The fix keeps 2.5 % more
  segments and took 1.5 times as long. Parts too short to be accepted are now skipped,
  with the same segments, which makes it as fast as the old code: 1.19 ms against 1.31.
- **Lsd Hough** takes 60 ms against 52 on BSDS500, and finds more of each line: it
  searched for edges along the wrong direction before
  ([83](https://github.com/waterben/LineExtraction/pull/83),
  [89](https://github.com/waterben/LineExtraction/pull/89)). On a filled rectangle
  the thesis release's detector covers 501 of the 960 edge pixels, today's 957.

**Not explained: `ALSqr`.** Today's code takes 12 % longer on BSDS500 and 31 % on MDB-Q
than the thesis' code with the same fix. It does 1 to 2 % more fits, on segments that are
slightly longer. The compiler version, the loop that checks the distances and the
computation of a line's direction are not the cause.

**What the benchmarks timed.** The thesis' benchmarks of the splits, line fits, NFA tests
and GPU transfers kept their output between the runs. Later ones allocated it anew inside
the timed part, until [184](https://github.com/waterben/LineExtraction/pull/184). On the
full-resolution images `FFT Cuda` took 24 ms with the allocation
([table](../../evaluation/performance/tables/zbook-2026-12-30/runtime-fft-plan-reuse.csv))
and takes 12 without.

**CUDA FFT.** The thesis' benchmark planned the transform on every run too, but with CUDA
11.5 a plan takes 0.18 ms on BSDS500. With CUDA 12.9 a run that plans takes 44 to 146 ms.
The benchmark now keeps the plan. Do the same, with `cv::cuda::createDFT`, in a program
that transforms more than one image.

**Number of runs.** `Conv CPU 3` looks slower with few runs. The thesis' release takes
0.026 ms on BSDS500 with 50 runs and 0.045 with 3.

**Small differences.** `Lsd Burns`, `Lsd Burns NMS` and `Lsd Hough` take 1.1 to 1.2 times as
long, measured without fast-math, whose share is not known. `Conv Cuda` with 3, 7 and 15
taps takes 1.1 to 1.2 times as long in the median, and less on BSDS500. The cause is not
known; its times also shift with what ran on the GPU before.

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

Both were built with `-c opt` and ran 3 times or more, so they compare with each other and not
with the release build above.

The methods that spend their time outside OpenCV, such as the splits, the edge
segment detection and the line fits, did not change.

## How to reproduce

```bash
./tools/scripts/setup_mdb_dataset.sh
./tools/scripts/prepare_mdb_benchmark.sh --thesis-scenes
bazel build --config=release //evaluation/performance:eval_performance
# above 0, or OpenCV runs without its AVX2 code
nm -C bazel-bin/evaluation/performance/eval_performance | grep -c opt_AVX2
# one benchmark at a time on an idle machine; the CSV files land in results/performance
for name in Threshold NMS SPE "Line fit" Split Segment SegEval LSD Gradient; do
  echo q | bazel-bin/evaluation/performance/eval_performance -lp -r 10 -f "$name"
done
bazel run //evaluation/python:runtime_summary -- \
  summarize results/performance --out results/runtime-per-dataset.csv
bazel run //evaluation/python:runtime_summary -- compare \
  evaluation/performance/tables/thesis-runtime.csv results/runtime-per-dataset.csv
```

The tables of this page come from the stored values:

```bash
bazel run //evaluation/python:runtime_summary -- compare \
  evaluation/performance/tables/thesis-runtime.csv \
  evaluation/performance/tables/zbook-2026-12-30/runtime-per-dataset.csv \
  evaluation/performance/tables/zbook-2026-12-30-release/runtime-per-dataset.csv
bazel run //evaluation/python:runtime_summary -- builds \
  evaluation/performance/tables/zbook-2026-12-30-release/runtime-per-build.csv
```

The GPU benchmarks, `-f "GPU Conv"` and `-f "GPU FFT"`, run in a build with
[CUDA](../BAZEL.md#cuda), with `-r 50`. The rows of
Gradient, Segment and LSD ran with `-r 3` on the 27 scenes that
`prepare_mdb_benchmark.sh` keeps without its option, built with `-c opt` in place of
`--config=release`, at [181](https://github.com/waterben/LineExtraction/pull/181).

`--thesis-scenes` keeps the thesis' 20 scenes.

The other builds of today's code:

```bash
bazel build --config=safe //evaluation/performance:eval_performance
bazel build --config=release --repo_env=CC=/usr/bin/gcc-10 --repo_env=CXX=/usr/bin/g++-10 \
  //evaluation/performance:eval_performance
```

The thesis' release is the tag `pre-release-0.1.0-submission-2025-08-05`, built by its own
CMake files with the compiler, flags and libraries named above. Its line fit, SegEval and
GPU tests have to be registered again. For Bazel, it was compiled with
`-fPIC -Wno-write-strings -O3 -ffast-math -DNDEBUG -std=gnu++17`. The fixes put into it are
the changes of [133](https://github.com/waterben/LineExtraction/pull/133) to `split.hpp`
and `nfa.hpp`.
