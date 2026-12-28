# Performance Benchmarking Suite

Benchmarks all core algorithms for computational efficiency. All benchmarks are compiled into a single binary (`eval_performance`) with a task registry that auto-discovers and runs all registered tests.

[← Back to Evaluation](../README.md)

## Benchmark Modules

All source files live in [src/](src/). The main entry point is [main.cpp](src/main.cpp), which drives the test registry.

| Source | Benchmark Area |
|---|---|
| [main.cpp](src/main.cpp) | Entry point, task registry, data provider setup, CLI options |
| [performance_test.hpp](src/performance_test.hpp) | Common header: `CVPerformanceTaskBase`, CUDA headers |
| [gradient.cpp](src/gradient.cpp) | Gradient operators: Sobel, Scharr, RCMG, SUSAN, quadrature, phase congruency |
| [nms.cpp](src/nms.cpp) | Non-Maximum Suppression and zero-crossing edge detection |
| [threshold.cpp](src/threshold.cpp) | Threshold estimation: Otsu, triangle, adaptive methods |
| [segment.cpp](src/segment.cpp) | Edge segment detection: connected components, edge chaining |
| [segment_eval.cpp](src/segment_eval.cpp) | NFA statistical validation of edge segments |
| [split.cpp](src/split.cpp) | Edge segment splitting and refinement |
| [spe.cpp](src/spe.cpp) | Sub-pixel edge localization: linear, quadratic, Gaussian interpolation |
| [line_fit.cpp](src/line_fit.cpp) | Line fitting on edge segments |
| [lsd.cpp](src/lsd.cpp) | Line Segment Detection variants (CC, chains, CP, EL, EP, Burns, FGIOI), each on one thread except `Lsd Chains CPU MT`, `LsdChains` on all cores |
| [gpuConv.cpp](src/gpuConv.cpp) | GPU convolution: CPU (one thread and all cores) vs OpenCL vs CUDA |
| [gpuFFT.cpp](src/gpuFFT.cpp) | GPU FFT: CPU (one thread and all cores) vs OpenCL vs CUDA with memory transfer analysis |
| [gpuGradient.cpp](src/gpuGradient.cpp) | GPU gradient: Sobel x and y derivatives, CPU (one thread and all cores) vs CUDA with and without transfers, and the switched gradient of `lib_gpu` (with magnitude and direction) in mode cpu, cuda and auto |
| [gpuFrequency.cpp](src/gpuFrequency.cpp) | GPU frequency-domain operators: the Log-Gabor quadrature filter and phase congruency (`PCLgf`, `PCSqf`) with their default parameters, CPU (one thread and all cores) and the switched operators of `lib_gpu` in mode cpu, cuda and auto |
| [gpuLsd.cpp](src/gpuLsd.cpp) | GPU line detectors, end to end: `LsdEL`, `LsdEP`, `LsdHoughP` and `LsdHough` from the image to the line segments, on the CPU's edge source (one thread and all cores) and on the switched one of `lib_gpu` in mode cpu, cuda and auto; and `LsdChains`, which switches as a whole, beside `LsdCC` |
| [support/device_task.hpp](support/device_task.hpp) | The task of the GPU tests that drops a time the CPU was measured for, tested by `test_device_task` |
| [support/parallel_edges.hpp](support/parallel_edges.hpp) | The multi-threaded CPU baseline of the edge source, tested by `test_parallel_edges` |
| [support/parallel_frequency.hpp](support/parallel_frequency.hpp) | The multi-threaded CPU baseline of the frequency-domain operators, tested by `test_parallel_frequency` |
| [support/parallel_bands.hpp](support/parallel_bands.hpp) | The multi-threaded CPU baselines (banded filters, a parallel FFT) and the scope that pins OpenCV to one thread, tested by `test_parallel_bands` |

A program of its own, [compare_line_chains](tools/compare_line_chains.cpp),
compares the line chains of `lib_gpu` (`LsdChains`) with `LsdCC` on annotated
images and times both ([results](#the-line-chains-beside-lsdcc)).
[measure_line_stream](tools/measure_line_stream.cpp) plays frames into the
`LineStream` of `lib_gpu` at a camera's rate and prints how long each took to its
segments, or with `--descriptors 9x7` to their LBD descriptors
([results](#oxygen-line-segments-at-a-cameras-rate)). What the stream promises is in
[the gpu-line-stream spec](../../openspec/specs/gpu-line-stream/spec.md).

## Building & Running

```bash
# Build
bazel build //evaluation/performance:eval_performance

# Run all benchmarks
bazel run //evaluation/performance:eval_performance

# Run with options (e.g., 50 repetitions, high priority, no show)
bazel run //evaluation/performance:eval_performance -- -r 50 -hp -ns
```

## Architecture

The benchmark framework uses a registry pattern:

- **`CVPerformanceTaskBase`** — Base class for all benchmark tasks
- **`addPerformanceTest()`** — Register a test in the global registry
- **`getDefaultProvider()`** — The datasets below: the synthetic drone-size frames, and BSDS500, MDB-Q/H/F and ETH3D via Bazel runfiles
- Each `.cpp` module registers its benchmarks via static initialization

## Datasets

Benchmarks use these image datasets: BSDS500 is downloaded by Bazel, MDB and ETH3D
by their setup scripts, and the synthetic frames are drawn at run time:

| Dataset | Source | Description |
|---------|--------|-------------|
| BSDS500 | `@bsds500` | Berkeley Segmentation Dataset (500 images) |
| MDB-Q | `//resources/datasets:mdb_q` | Middlebury quarter resolution |
| MDB-H | `//resources/datasets:mdb_h` | Middlebury half resolution |
| MDB-F | `//resources/datasets:mdb_f` | Middlebury full resolution |
| ETH3D | `//resources/datasets:eth3d` | ETH3D's high-resolution multi-view images, each named `<scene>/<file>` so scenes keep separate result rows, once `./tools/scripts/setup_eth3d.sh` downloaded them; empty otherwise |
| Synthetic-1920x1080 | drawn at run time | One reproducible 1080p frame, the drone's low-latency size |
| Synthetic-3840x2160 | drawn at run time | One reproducible 4K frame, the drone's high-accuracy size |

The synthetic frames are drawn by `syntheticFrame` in
[support/providers.hpp](support/providers.hpp) from a fixed seed: rectangles,
ellipses and lines of random gray levels on a gradient, with mild noise, so they
have edges at every scale and, from the same OpenCV, the same pixels on every
run and machine.
`test_providers` holds them to their size and to repeating, and the ETH3D
provider to being empty without a download and to naming each image by its scene.

## GPU Support

The required behavior of these benchmarks is specified in
[the evaluation-gpu-benchmark spec](../../openspec/specs/evaluation-gpu-benchmark/spec.md).

The GPU benchmarks (gpuConv, gpuFFT, gpuGradient, gpuFrequency, gpuLsd) run in a build with CUDA, which needs a
CUDA toolkit and an NVIDIA GPU ([CUDA](../../docs/BAZEL.md#cuda)):

```bash
# The CUDA results against the CPU's
bazel test --//tools/bazel/features:cuda=true //evaluation/performance:test_cuda

# The GPU benchmarks alone, printed to the console
bazel run -c opt --//tools/bazel/features:cuda=true //evaluation/performance:eval_performance -- -lp -co -f GPU
```

`./tools/scripts/detect_bazel_features.sh` turns the flag on for good on a
machine with a toolkit. `Conv Cuda`, `FFT Cuda` and `Gradient Cuda` include the
memory transfer, the `NT` tasks do not.

Every CPU task of the comparison runs twice. The `CPU ST` task is OpenCV's
whole-image call with its thread count pinned to 1 for the warmup and every
timed run, since OpenCV parallelizes some calls on its own. The `CPU MT` task
uses every core OpenCV's thread count allows (`cv::getNumThreads()`): the blur
and the gradient run in horizontal bands, one per thread, each filtered with a
kernel radius of rows above and below it as an image of its own
(`cv::BORDER_ISOLATED`) and cropped, so its result equals the whole-image call
bit for bit, and reuse their band buffers between runs; the FFT runs its row pass and its column pass with
`cv::DFT_ROWS` on bands of rows, with a transpose between, and agrees with the
single-threaded spectrum within a relative 1e-4. `test_parallel_bands` holds
both to those results:

```bash
bazel test //evaluation/performance:test_parallel_bands
```

The CPU classes of the frequency-domain operators run on one thread, and the
library has no parallel version of them. The `CPU MT` rows of `gpuFrequency` are
[support/parallel_frequency.hpp](support/parallel_frequency.hpp): the same
filters, with every transform a parallel FFT as above and the per-pixel work in
bands. `test_parallel_frequency` holds its responses to those of the CPU classes
within 1e-3 of the largest value, and its magnitude within 5e-3.

```bash
bazel test //evaluation/performance:test_parallel_frequency
```

Each row of `GPU Frequency` is timed from the image in host memory to the
results a line detector reads, the same on the CPU and on the GPU: both odd
components (`odd(ox, oy)`, for the non-maximum suppression) and the magnitude
it thresholds, which is the odd magnitude `odd()` for `QuadratureLGF` and
`phaseCongruency()` for `PCLgf` and `PCSqf`. The even response, direction,
energy and phase are not read. A `Switched Cuda` time holds the upload, the
transforms on the card, the download of those three planes and, for phase
congruency, the noise estimate on the host. The filter bank is built before the
timed runs, and each task makes its operator for one image and frees it
afterwards, so the banks of all rows are never held at once.

One cell stays empty rather than hold a wrong time: a `Switched Cuda` task whose
operator ran on the CPU, for lack of a device or of its memory, prints the
reason and records nothing. The
column's `TOTAL` then covers fewer images than the others and is not comparable
with them; it reads `0.000` when the column holds no time at all.

`Switched Auto` follows the calibration file of the machine, and without one the
default threshold of 76,800 pixels. When the card fails on an image, its time
holds the failed attempt and the CPU run, which is what a caller pays.

```bash
bazel run -c opt --//tools/bazel/features:cuda=true //evaluation/performance:eval_performance -- -lp -r 10 -f "GPU Frequency"
```

Each row of `GPU Lsd` is timed from the image in host memory to the line segments,
with the parameters the test `LSD` uses for the detector; `LsdHough` keeps its
default of 150 votes. The detectors differ in their edge source only. In a
`Switched Cuda` row the card computes the derivatives, the magnitude, the
suppression and the seeds, and for `LsdHoughP` and `LsdHough` links the edges.
`LsdHough` also downloads the derivatives and computes the direction on the CPU,
because `LsdLd`, which it uses, fills results that nobody reads. What
follows (tracing, splitting and fitting, or OpenCV's Hough transform) runs on one
CPU thread in every row, so its share bounds the gain. `CPU MT` spreads the same
edge source over all cores with
[support/parallel_edges.hpp](support/parallel_edges.hpp): one band of rows per
thread, each a CPU source of its own, whose results `test_parallel_edges` holds to
those of the CPU source, equal in every pixel and seed. Its linking stays on one
thread. `LsdHough` is `LsdLd` over `LdHough`, so the rows cover that class too. A row
that fell back to the CPU stays empty here as well.

`GPU Lsd Chains` times `LsdChains` the same way, which runs whole on the CPU or on the
card, beside `LsdCC` on one thread, both with the parameters of the test `LSD`;
`LsdCC` also searches gaps of up to 3 pixels, which the chains do not. The `CPU MT` row
is mode cpu, which uses all cores. The filter `GPU Lsd` runs both tests,
`GPU Lsd Chains` only this one.

```bash
bazel run -c opt --//tools/bazel/features:cuda=true //evaluation/performance:eval_performance -- -lp -r 10 -f "GPU Lsd"
```

Every task runs on every image of every data set present, which takes hours with
the 500 images of BSDS500. The console table of `-co` shows only the first
images; the CSV file the command writes holds them all.

The CUDA FFT tasks plan the transform once per image
size, with `cv::cuda::createDFT`, and reuse that plan on every timed run, so
their times hold the transform alone and not its planning. The OpenCL tasks
run only where OpenCV has an OpenCL device; the OpenCV this repository builds
has OpenCL off.

## Measured results

The tables of calibration runs over image sizes repeat samples of the files in
[calibration/](calibration/); `tools/quality/tests/test_calibration_tables.py` fails when
a cell is no recorded sample.

### oxygen: GTX 1060, CUDA 12.6

GeForce GTX 1060 6 GB (Pascal, compute capability 6.1), driver 560.94, CUDA
12.6.85, Ryzen 5 3600 (6 cores, 12 threads), in a Docker container under WSL 2
(Ubuntu 24.04, GCC 13), `-c opt`. `test_cuda` passes all 5 cases on the GPU,
in the default build, which compiles OpenCV's kernels to PTX, and in a build
for `sm_61`. The benchmark ran `-r 50 -co -f GPU`; the container could not
raise its priority, so some rows vary a lot between runs, above all `CPU MT`
and the transfers at 1920x1080.

Mean time per frame in ms, default build / `sm_61` build, from the benchmark's
means. BSDS500 is the mean over its 500 images (0.15 MP); the two larger
columns are the synthetic frames. The native build is selected with
`--@@rules_cuda+//cuda:archs=sm_61`, the flag under its canonical repository
name; `--@rules_cuda//cuda:archs=sm_61` is the same one. It reaches
OpenCV's kernels (51 `sm_61` objects and no PTX in the binary) and removes the
driver's first-call compilation, but shows no consistent difference in the
timed runs.

| Task | BSDS500 | 1920x1080 | 3840x2160 |
|---|---|---|---|
| Conv CPU ST 3 | 0.10 / 0.10 | 1.19 / 1.19 | 4.42 / 4.81 |
| Conv CPU MT 3 | 0.03 / 0.03 | 0.49 / 0.27 | 1.27 / 1.30 |
| Conv Cuda 3 | 0.37 / 0.40 | 0.96 / 0.90 | 2.80 / 2.70 |
| Conv Cuda NT 3 | 0.13 / 0.14 | 0.36 / 0.34 | 1.09 / 1.12 |
| Conv CPU ST 7 | 0.60 / 0.63 | 7.25 / 6.99 | 27.85 / 27.44 |
| Conv CPU MT 7 | 0.12 / 0.13 | 2.14 / 1.21 | 4.93 / 4.77 |
| Conv Cuda 7 | 0.40 / 0.43 | 1.29 / 1.23 | 3.92 / 3.68 |
| Conv Cuda NT 7 | 0.16 / 0.18 | 0.61 / 0.64 | 2.20 / 2.18 |
| Conv CPU ST 15 | 1.23 / 1.32 | 14.06 / 13.77 | 54.90 / 52.55 |
| Conv CPU MT 15 | 0.30 / 0.36 | 3.85 / 2.65 | 9.63 / 9.27 |
| Conv Cuda 15 | 0.47 / 0.50 | 1.74 / 1.80 | 6.15 / 6.47 |
| Conv Cuda NT 15 | 0.23 / 0.25 | 1.12 / 1.19 | 4.40 / 4.27 |
| Conv CPU ST 31 | 2.88 / 3.09 | 27.66 / 27.87 | 105.47 / 105.57 |
| Conv CPU MT 31 | 0.89 / 1.05 | 7.35 / 6.24 | 21.91 / 19.44 |
| Conv Cuda 31 | 0.60 / 0.63 | 2.73 / 2.90 | 10.61 / 10.15 |
| Conv Cuda NT 31 | 0.37 / 0.39 | 2.14 / 2.23 | 8.65 / 8.56 |
| FFT CPU ST | 3.27 / 3.51 | 44.53 / 48.72 | 209.33 / 218.66 |
| FFT CPU MT | 1.04 / 1.19 | 13.22 / 13.32 | 66.23 / 71.88 |
| FFT Cuda | 1.42 / 1.44 | 7.00 / 4.45 | 50.22 / 50.60 |
| FFT Cuda NT | 1.08 / 1.09 | 1.05 / 1.05 | 3.48 / 3.51 |
| Gradient CPU ST | 0.44 / 0.47 | 5.79 / 6.52 | 23.19 / 24.51 |
| Gradient CPU MT | 0.11 / 0.15 | 1.75 / 2.05 | 9.49 / 10.57 |
| Gradient Cuda | 0.68 / 0.90 | 4.07 / 4.56 | 9.32 / 10.17 |
| Gradient Cuda NT | 0.24 / 0.32 | 0.80 / 0.86 | 2.34 / 2.31 |

What the means show on this card, against the multi-threaded CPU:

- A small 3x3 convolution and the gradient on 0.15 MP or 1080p are faster on
  the CPU, since the transfer costs more than the work; at 3840x2160 the gradient
  is on a par (9.5 against 9.3 ms).
- Convolutions with 7x7 and larger kernels, and the FFT from 1080p up, are
  faster on the GPU with its transfer; without it, the FFT takes 1.05 ms at
  1080p against 13.2 ms.
- A frame already on the GPU wins nearly every task at 1080p and 4K; the 3x3
  convolution at 1080p is the exception in the `sm_61` build (0.34 against 0.27 ms).

### oxygen: the calibration of the switched gradient

`lsfm_gpu_calibrate` on the GTX 1060 above (driver 561.17, CUDA 12.6, `sm_61`),
run in the WSL container and again natively on Windows with the same outcome.
Each cell is CPU / GPU in ms for the whole switched gradient: the Sobel, Scharr
or Gaussian derivatives, the magnitude and the direction, with the copy to and
from the GPU counted. The files are in
[calibration/](calibration/): `oxygen-gtx1060-0.15-8MP.json` is the default
sweep, `oxygen-gtx1060-small.json` a run with `--sizes 64x64,...,512x384`.
`DeviceMatchesCpu` and all other tests of `//libs/gpu` pass on both systems.
The CPU's Sobel of 7 taps summed whole numbers then; its weights are scaled now
and have fractions, so its time can differ.

| Pixels | sobel.3 | scharr.3 | sobel.7 | gaussian.7 |
|---|---|---|---|---|
| 4096 | 0.16 / 0.67 | 0.17 / 0.67 | 0.18 / 0.65 | 0.18 / 0.75 |
| 16384 | 0.64 / 0.69 | 0.64 / 1.38 | 0.72 / 0.68 | 0.71 / 0.68 |
| 19200 | 0.74 / 1.39 | 0.76 / 0.67 | 0.84 / 0.67 | 0.82 / 0.68 |
| 65536 | 2.51 / 0.76 | 2.55 / 0.76 | 2.84 / 0.79 | 2.77 / 0.78 |
| 76800 | 2.92 / 1.53 | 2.99 / 0.89 | 3.31 / 0.81 | 3.21 / 0.82 |
| 153600 | 5.76 / 1.11 | 6.56 / 1.68 | 6.50 / 1.78 | 6.34 / 1.05 |
| 196608 | 7.43 / 1.03 | 7.55 / 1.07 | 8.46 / 1.85 | 8.19 / 1.20 |
| 307200 | 11.57 / 1.47 | 11.67 / 2.03 | 13.00 / 2.15 | 12.69 / 1.56 |
| 786432 | 29.41 / 2.52 | 29.78 / 3.13 | 32.95 / 2.65 | 32.50 / 2.67 |
| 921600 | 34.44 / 2.79 | 34.88 / 3.49 | 38.58 / 2.94 | 38.16 / 3.77 |
| 2073600 | 77.78 / 5.16 | 78.48 / 6.18 | 88.11 / 7.20 | 86.76 / 6.76 |
| 3686400 | 137.66 / 8.30 | 140.14 / 10.38 | 155.04 / 9.44 | 152.99 / 8.79 |
| 8294400 | 310.39 / 25.40 | 318.01 / 21.90 | 351.43 / 23.51 | 343.46 / 20.09 |

On this card the GPU path of the switched gradient is faster from about 20 000
to 65 000 pixels (the smallest sizes are noisy: 0.7 ms is the floor of a GPU
call). The CPU path here is the one the calibration times, which also computes
magnitude and direction, so it is not comparable to the `Gradient CPU MT`
rows above, which are the two Sobel derivatives alone on all cores. The
`kDefaultMinPixels` applies only to a machine with no calibration; `auto` with this card's file switches at the crossover found.

### oxygen: the frequency-domain operators

`GPU Frequency` on the GTX 1060 above: GTX 1060 6 GB, driver 561.17, CUDA 12.6.85,
an `sm_61` build, Ryzen 5 3600 (6 cores, 12 threads), 16 GB of memory for WSL 2
(Ubuntu 24.04, GCC 13), `-c opt`, 10 runs per image, since one run of the CPU
class takes up to 15 s. Mean and standard deviation per frame in ms, over all
runs of a column's images: five BSDS500 images (0.15 MP), the two synthetic
frames, and two synthetic images of ETH3D's size, 6048x4032 (24.4 MP), with
rectangles, circles, lines and light noise in place of its photos. The transforms
and the per-pixel work do not depend on an image's content. No calibration file
was loaded. Other jobs ran on the machine for 13 s, most likely during the
`PCSqf CPU ST` runs at 6048x4032.

| Task | BSDS500 | 1920x1080 | 3840x2160 | 6048x4032 |
|---|---|---|---|---|
| QuadratureLGF CPU ST | 11.24 ± 0.62 | 188.2 ± 14.7 | 855.3 ± 48.9 | 4171 ± 49 |
| QuadratureLGF CPU MT | 5.30 ± 1.69 | 66.66 ± 1.47 | 262.0 ± 2.4 | 1121 ± 29 |
| QuadratureLGF Switched CPU | 11.22 ± 0.40 | 168.3 ± 4.6 | 883.1 ± 27.6 | 4177 ± 63 |
| QuadratureLGF Switched Cuda | 1.39 ± 0.31 | 8.21 ± 0.08 | 29.52 ± 0.17 | 227.1 ± 11.3 |
| QuadratureLGF Switched Auto | 11.08 ± 0.15 | 172.6 ± 11.3 | 29.33 ± 0.09 | 223.2 ± 6.6 |
| PCLgf CPU ST | 37.95 ± 0.58 | 615.0 ± 10.2 | 3064 ± 52 | 14690 ± 141 |
| PCLgf CPU MT | 16.17 ± 3.90 | 223.0 ± 4.3 | 878.3 ± 9.1 | 3432 ± 107 |
| PCLgf Switched CPU | 38.03 ± 0.53 | 615.7 ± 5.7 | 3096 ± 45 | 14608 ± 106 |
| PCLgf Switched Cuda | 6.88 ± 1.73 | 44.01 ± 1.04 | 184.8 ± 2.4 | 644.2 ± 21.6 |
| PCLgf Switched Auto | 38.45 ± 1.40 | 619.0 ± 6.2 | 189.6 ± 1.1 | 636.1 ± 19.3 |
| PCSqf CPU ST | 37.99 ± 0.42 | 629.4 ± 22.7 | 3171 ± 58 | 15000 ± 168 |
| PCSqf CPU MT | 14.66 ± 0.69 | 177.2 ± 13.7 | 863.4 ± 9.5 | 3481 ± 42 |
| PCSqf Switched CPU | 38.22 ± 1.25 | 633.8 ± 20.3 | 3166 ± 47 | 14990 ± 122 |
| PCSqf Switched Cuda | 6.43 ± 0.19 | 40.28 ± 0.54 | 197.8 ± 6.8 | 640.0 ± 8.4 |
| PCSqf Switched Auto | 38.39 ± 1.32 | 632.8 ± 22.1 | 199.9 ± 6.1 | 627.4 ± 15.6 |

- The GPU, transfers included, is faster than the multi-threaded CPU at every
  size measured: the quadrature filter by a factor of 3.8 at 0.15 MP, 8.1 at
  1080p, 8.9 at 4K and 4.9 at 24.4 MP, and phase congruency by 2.3 at 0.15 MP
  and by 4.4 to 5.4 above. The crossover therefore lies below 0.15 MP.
- At 1080p the quadrature filter takes 8 ms, phase congruency 40 to 44 ms, more
  than a 30 Hz frame allows on this card.
- `Switched Auto` shows the default threshold of that time, 4,000,000 pixels: it
  stayed on the CPU at 1080p, where the GPU takes a fourteenth to a twenty-first
  of its time.
  A calibration file removes that.
- At 24.4 MP up to 5294 of the card's 6144 MiB were in use, about 650 of them by
  other programs, so an image much larger does not fit.

`lsfm_gpu_calibrate` on the same machine, nine repetitions, CPU / GPU in ms, the
CPU being the single-threaded CPU class:

| Pixels | quadrature_lgf.1 | pc_lgf.4 | pc_sqf.4 |
|---|---|---|---|
| 19200 | 1.77 / 1.01 | 4.32 / 4.13 | 4.16 / 10.41 |
| 76800 | 6.73 / 1.63 | 17.40 / 10.04 | 15.47 / 11.44 |
| 153600 | 14.09 / 1.68 | 33.98 / 6.48 | 33.74 / 6.35 |
| 307200 | 29.86 / 2.63 | 74.78 / 14.09 | 73.78 / 10.79 |
| 786432 | 73.48 / 5.34 | 185.34 / 21.75 | 184.05 / 21.02 |
| 921600 | 90.73 / 5.75 | 237.76 / 24.63 | 233.50 / 24.56 |
| 2073600 | 244.95 / 12.73 | 682.76 / 53.96 | 671.71 / 78.16 |
| 3686400 | 448.82 / 22.50 | 1190.13 / 140.62 | 1207.64 / 137.00 |
| 8294400 | 1265.82 / 116.13 | 3491.79 / 287.91 | 3590.78 / 291.06 |

The GPU wins from 19,200 pixels, the smallest size of the sweep, for the
quadrature filter and from 76,800 for phase congruency; a crossover needs a GPU
time of at most 95 % of the CPU's, so `pc_lgf`'s 4.13 against 4.32 ms does not count.
Both columns are higher than in the benchmark at large sizes. The calibration
computes and reads every result, seven or eight planes, and the benchmark three,
which explains a part of it; the rest was not examined. The file, which also
holds the gradients of that run, is
[calibration/oxygen-gtx1060-frequency.json](calibration/oxygen-gtx1060-frequency.json).

### oxygen: descriptor matching

`SwitchedMatcher` on the GTX 1060 above (driver 561.17, CUDA 12.6, `sm_61`,
`-c opt`, WSL container), measured on 2026-12-21: n query against n candidate
descriptors of 72 values, `k` = 2, copies included. The CPU matcher runs on one
thread, so the last column compares the GPU with one core of the Ryzen 5 3600.
The tests of `//libs/gpu`, `DevicePath.DeviceMatchesCpu` among them, pass there,
and `test_switched_matcher` and `test_calibrate` pass natively on Windows.

`bench_matcher`, means of 3 repetitions:

| n | CPU | GPU | CPU time / GPU time |
|---|---|---|---|
| 1000 | 155 ms | 1.38 ms | 112 |
| 4000 | 2706 ms | 10.2 ms | 265 |
| 10000 | 17489 ms | 52.8 ms | 331 |

`lsfm_gpu_calibrate`, medians of 9 repetitions
([oxygen-gtx1060-matching.json](calibration/oxygen-gtx1060-matching.json), the
matching operation of the run):

| n | Pairs | CPU | GPU |
|---|---|---|---|
| 50 | 2500 | 0.32 ms | 0.24 ms |
| 100 | 10000 | 1.61 ms | 0.27 ms |
| 250 | 62500 | 9.12 ms | 0.37 ms |
| 500 | 250000 | 37.4 ms | 0.89 ms |
| 1000 | 1000000 | 154 ms | 1.45 ms |
| 2000 | 4000000 | 656 ms | 3.30 ms |
| 4000 | 16000000 | 2694 ms | 10.5 ms |

The GPU is faster at every size measured, so the crossover is at 2500 pairs or
below. The run used the default threshold of that time, 4 000 000 pairs, and
so matched 1000 against 1000 on the CPU; on a card like this one, run
`lsfm_gpu_calibrate` once.

### oxygen: the LBD descriptor

`SwitchedLbd` on the same card and build, measured on 2026-12-22: random lines of
20 to 180 pixels in the `short` gradients of a 1920x1080 image, 9 bands of 7
rows, copies included. The CPU path is `FdcLBD` on one thread, so the last column
compares the GPU with one core of the Ryzen 5 3600. The GPU's descriptors equal
the CPU's to the last bit there, on Linux and natively on Windows
(`DevicePath.DeviceMatchesCpu`).

`bench_lbd`, means of 3 repetitions:

| Lines | CPU | GPU | CPU time / GPU time |
|---|---|---|---|
| 1000 | 160 ms | 4.85 ms | 33 |
| 4000 | 630 ms | 14.0 ms | 45 |
| 10000 | 1608 ms | 32.2 ms | 50 |

The `lbd.9x7` operation of an `lsfm_gpu_calibrate` run, medians of 9 repetitions
from 50 to 4000 lines, is in
[oxygen-gtx1060-lbd.json](calibration/oxygen-gtx1060-lbd.json). The GPU is faster
at every size measured, so the crossover is at 50 lines or below. Other jobs used
the machine's CPU during most of that run; the largest size took 1.7 times as
long on the GPU in an earlier one.

### oxygen: the left-right descriptor

`SwitchedLrDescriptor` on the same card, build and lines, measured on 2026-12-22,
with a `uchar` image beside the gradients, copies included. The CPU path is
`FdcGenericLR` on one thread. The GPU's descriptors equal the CPU's to the last
bit there, on Linux and natively on Windows (`DevicePath.DeviceMatchesCpu`).

`bench_lr_descriptor`, means of 3 repetitions:

| Lines | CPU | GPU | CPU time / GPU time |
|---|---|---|---|
| 1000 | 6.87 ms | 1.54 ms | 4.5 |
| 4000 | 27.4 ms | 2.86 ms | 9.6 |
| 10000 | 71.0 ms | 5.25 ms | 13.5 |

The `lr.grad_img` operation of an `lsfm_gpu_calibrate` run, medians of 9
repetitions from 50 to 4000 lines, is in
[oxygen-gtx1060-lr.json](calibration/oxygen-gtx1060-lr.json). The descriptor
samples 4 rows where the LBD descriptor samples 63, so the upload of the images
decides: the CPU is faster up to 100 lines, the GPU from 250.

### oxygen: the line filters

`SwitchedStereoLineFilter` and `SwitchedMotionLineFilter` with their default
settings on the same card and build, measured on 2026-12-23: as many lines of 20 to
180 pixels on both sides, drawn at random in 1920x1080 pixels, copies included. The
CPU path is `create` of `StereoLineFilter` and of `MotionLineFilter` on one thread.
The GPU's lists equal the CPU's, on Linux and natively on Windows (the
`DeviceMatchesCpu` cases of `test_switched_line_filter`).

`bench_line_filter`, medians of 5 repetitions on Linux and of 3 on Windows:

| Filter | Lines per side | Pairs kept | CPU, Linux | GPU, Linux | CPU, Windows | GPU, Windows |
|---|---|---|---|---|---|---|
| Stereo | 300 | 836 | 0.088 ms | 0.23 ms | 0.11 ms | 0.20 ms |
| Stereo | 1000 | 8983 | 1.03 ms | 0.49 ms | 1.09 ms | 0.37 ms |
| Stereo | 4000 | 142469 | 15.2 ms | 3.83 ms | 15.3 ms | 4.06 ms |
| Stereo | 10000 | 892645 | 101 ms | 24.5 ms | 96.1 ms | 25.5 ms |
| Motion | 300 | 121 | 0.39 ms | 0.28 ms | 0.71 ms | 0.37 ms |
| Motion | 1000 | 1433 | 1.88 ms | 0.77 ms | 2.70 ms | 0.77 ms |
| Motion | 4000 | 23274 | 14.3 ms | 4.59 ms | 19.0 ms | 4.64 ms |
| Motion | 10000 | 147205 | 78.7 ms | 24.9 ms | 94.9 ms | 24.2 ms |

The card's clock moved between 0.94 and 1.97 GHz during the runs, and CI jobs
loaded some cores, during the Linux filter run most. Read the rows of a few hundred
lines with that in mind.

Since then the host reads the kept pairs from the device's bits on several threads,
here 12. The GPU path on Linux before and after that change, measured on 2026-12-25,
medians of 5 repetitions:

| Filter | Lines per side | One thread | Several threads |
|---|---|---|---|
| Stereo | 1000 | 0.41 ms | 0.35 ms |
| Stereo | 4000 | 3.08 ms | 1.91 ms |
| Stereo | 10000 | 20.4 ms | 9.54 ms |
| Motion | 1000 | 0.67 ms | 0.66 ms |
| Motion | 4000 | 4.45 ms | 4.11 ms |
| Motion | 10000 | 23.0 ms | 21.3 ms |

The motion filter keeps far fewer pairs, so there is less to read. Its difference may
also come from the card's clock, which was 7 % higher in the later run.

The two operations of an `lsfm_gpu_calibrate` run on Linux, medians of 9
repetitions from 50 to 4000 lines per side, are in
[oxygen-gtx1060-filters.json](calibration/oxygen-gtx1060-filters.json). Two runs on
Linux and one on Windows put the crossover of `filter.stereo` at 250000 to 1000000
line pairs, and that of `filter.motion` at 2500 to 62500: the two sides are close
around it. Two runs on 2026-12-25 put both at 250000. The default thresholds are 250000 pairs (500 lines per side) for
`filter.stereo` and 62500 (250 lines) for `filter.motion`.

### oxygen: the line matchers

`SwitchedStereoLineMatcher` and `SwitchedMotionLineMatcher` with their default
settings, measured on 2026-12-23 on the same card and build: `bench_line_matcher`
matches lines of 20 to 180 pixels in a 1920x1080 image of noise with the same lines
moved by 8 pixels, so that every line has a partner. A time is that of one call,
from the gradients and lines on the host to the matches on the host. `StereoLineMatcher`
and `MotionLineMatcher` of `lib_lfd` run on one thread, as does the CPU path of the
switched classes, which takes about as long; the CPU columns below are the latter.
Matches are equal on both backends
(the `DeviceMatchesCpu` cases of `test_switched_line_matcher`).

Medians of 5 repetitions on Linux and of 3 on Windows:

| Matcher | Lines | Matches | CPU, Linux | GPU, Linux | CPU, Windows | GPU, Windows |
|---|---|---|---|---|---|---|
| Stereo | 100 | 100 | 1.58 ms | 4.63 ms | 1.74 ms | 2.86 ms |
| Stereo | 300 | 300 | 7.15 ms | 4.45 ms | 6.38 ms | 3.20 ms |
| Stereo | 1000 | 995 | 22.6 ms | 5.15 ms | 21.3 ms | 3.43 ms |
| Stereo | 4000 | 3961 | 103 ms | 7.73 ms | 93.1 ms | 6.47 ms |
| Stereo | 10000 | 9886 | 264 ms | 15.1 ms | 269 ms | 13.9 ms |
| Motion | 100 | 91 | 1.73 ms | 4.23 ms | 2.10 ms | 3.05 ms |
| Motion | 300 | 281 | 6.73 ms | 4.05 ms | 7.19 ms | 3.16 ms |
| Motion | 1000 | 958 | 23.0 ms | 4.51 ms | 22.8 ms | 3.77 ms |
| Motion | 4000 | 3856 | 87.0 ms | 9.03 ms | 95.7 ms | 8.68 ms |
| Motion | 10000 | 9645 | 269 ms | 21.7 ms | 272 ms | 22.6 ms |

With descriptors the caller already has (`match_descriptors`, stereo), the two
backends take the same time at 1000 lines (CPU 0.78 ms, GPU 0.74 ms on Linux), and
the GPU is 11 times as fast at 10000 (64.2 ms against 5.6 ms).

The calibration of the two operations is in
[oxygen-gtx1060-matchers.json](calibration/oxygen-gtx1060-matchers.json), measured on
2026-12-25 with lines that all have partners, as in the benchmark. Two runs put the
crossover of both at 62500 line pairs (250 lines per side), which is also the default
threshold of `match.stereo` and `match.motion`.

### oxygen: the edge sources and the line detectors

The switched edge source on the GTX 1060 above (driver 561.17, CUDA 12.6.85, `sm_61`,
`-c opt`, WSL container, Ryzen 5 3600 with 12 threads), measured on 2026-12-23 with no
other work on the machine. `test_switched_edge_source`, which holds the GPU's edges to
the CPU's, passes there and natively on Windows.

`lsfm_gpu_calibrate`, medians of 9 repetitions, CPU / GPU in ms, the CPU on one thread
([oxygen-gtx1060-edges.json](calibration/oxygen-gtx1060-edges.json), the edge sources of
the run):

| Pixels | edges.sobel.3 | edges.scharr.3 | edges.sobel.3.laplace.3 |
|---|---|---|---|
| 19200 | 0.29 / 0.64 | 0.29 / 0.49 | 0.28 / 1.47 |
| 76800 | 1.12 / 0.77 | 1.16 / 0.66 | 1.05 / 1.75 |
| 153600 | 2.20 / 0.86 | 2.29 / 0.79 | 2.20 / 2.09 |
| 307200 | 4.38 / 1.15 | 4.53 / 0.97 | 4.38 / 2.67 |
| 786432 | 11.17 / 1.99 | 11.53 / 2.27 | 10.66 / 4.33 |
| 921600 | 12.97 / 2.82 | 13.41 / 1.96 | 13.50 / 4.60 |
| 2073600 | 33.73 / 3.91 | 30.97 / 3.87 | 28.29 / 8.82 |
| 3686400 | 52.57 / 7.10 | 54.75 / 6.46 | 50.43 / 14.59 |
| 8294400 | 118.62 / 14.26 | 123.05 / 14.24 | 113.21 / 31.23 |

The GPU wins from 76,800 pixels with a Sobel or a Scharr gradient and from 307,200 with
the Laplacian, whose lead at 153,600 is below the 5 % a crossover needs, and takes an eighth of the time of one CPU thread at 3840x2160, or a
quarter with the Laplacian. In two more runs a single slow GPU sample moved the
crossover of the Sobel source to 153,600; the others stayed. The default `min_pixels`
of 76,800 therefore fits the gradients, and is too low for the Laplacian, where it costs
up to 0.7 ms per image.

`GPU Lsd`, 10 runs per image, mean and standard deviation per image in ms, over all runs
of a column's images: 100007, 100039, 100099, 10081 and 101027 of BSDS500 (0.15 MP) and
the two synthetic frames. Each cell holds two runs of the benchmark, the second with the
calibration above. Both choose the GPU for every image in mode `auto`, so the two differ
only by chance.

| Task | BSDS500 | 1920x1080 | 3840x2160 |
|---|---|---|---|
| Lsd EL CPU ST | 3.72 ± 0.20 / 3.74 ± 0.39 | 58.48 ± 0.33 / 57.95 ± 0.33 | 235.8 ± 2.5 / 239.9 ± 4.7 |
| Lsd EL CPU MT | 2.43 ± 0.18 / 2.34 ± 0.19 | 34.56 ± 1.16 / 32.78 ± 2.16 | 141.1 ± 1.6 / 139.5 ± 2.9 |
| Lsd EL Switched CPU | 3.64 ± 0.26 / 3.63 ± 0.28 | 58.82 ± 1.42 / 58.09 ± 1.39 | 240.8 ± 1.2 / 238.0 ± 4.8 |
| Lsd EL Switched Cuda | 3.28 ± 1.02 / 4.32 ± 0.69 | 32.95 ± 0.21 / 31.48 ± 0.04 | 185.3 ± 6.8 / 130.4 ± 0.3 |
| Lsd EL Switched Auto | 3.32 ± 0.94 / 4.30 ± 0.71 | 32.45 ± 0.34 / 32.89 ± 1.35 | 182.9 ± 0.8 / 141.5 ± 12.0 |
| Lsd EP CPU ST | 4.46 ± 0.53 / 4.37 ± 0.52 | 71.02 ± 0.76 / 69.63 ± 0.41 | 286.4 ± 1.6 / 289.4 ± 4.9 |
| Lsd EP CPU MT | 3.16 ± 0.41 / 3.02 ± 0.37 | 48.19 ± 1.30 / 44.30 ± 0.30 | 189.5 ± 5.8 / 187.0 ± 1.9 |
| Lsd EP Switched CPU | 4.29 ± 0.54 / 4.23 ± 0.37 | 70.96 ± 0.78 / 71.19 ± 3.01 | 285.9 ± 2.9 / 287.5 ± 8.2 |
| Lsd EP Switched Cuda | 4.08 ± 0.89 / 4.89 ± 0.90 | 45.47 ± 0.13 / 45.27 ± 1.65 | 182.4 ± 0.7 / 237.2 ± 8.8 |
| Lsd EP Switched Auto | 3.90 ± 0.94 / 4.94 ± 0.68 | 45.63 ± 0.46 / 45.43 ± 0.12 | 180.4 ± 4.5 / 232.9 ± 1.7 |
| Lsd HoughP CPU ST | 28.41 ± 3.41 / 28.81 ± 3.75 | 394.4 ± 8.0 / 379.6 ± 8.0 | 1769 ± 24 / 1750 ± 24 |
| Lsd HoughP CPU MT | 27.18 ± 3.28 / 27.47 ± 3.48 | 380.2 ± 8.9 / 357.5 ± 8.1 | 1656 ± 18 / 1652 ± 29 |
| Lsd HoughP Switched CPU | 29.18 ± 4.38 / 28.39 ± 3.53 | 423.8 ± 20.9 / 380.8 ± 6.8 | 1762 ± 19 / 1752 ± 16 |
| Lsd HoughP Switched Cuda | 28.64 ± 4.12 / 30.43 ± 4.16 | 417.0 ± 14.3 / 388.0 ± 8.9 | 1626 ± 21 / 1651 ± 33 |
| Lsd HoughP Switched Auto | 28.75 ± 4.08 / 30.67 ± 4.82 | 422.5 ± 19.8 / 381.2 ± 6.4 | 1675 ± 28 / 1681 ± 25 |
| Lsd Hough CPU ST | 58.76 ± 6.03 / 59.44 ± 8.36 | 905.8 ± 28.3 / 922.8 ± 12.5 | 4121 ± 374 / 3900 ± 386 |
| Lsd Hough CPU MT | 55.08 ± 6.63 / 56.97 ± 7.64 | 813.1 ± 7.6 / 848.9 ± 11.2 | 4210 ± 59 / 3882 ± 45 |
| Lsd Hough Switched CPU | 58.95 ± 6.00 / 60.66 ± 10.15 | 888.8 ± 17.5 / 877.4 ± 9.8 | 4327 ± 263 / 4065 ± 132 |
| Lsd Hough Switched Cuda | 59.61 ± 8.35 / 61.49 ± 8.05 | 893.2 ± 24.0 / 882.0 ± 32.5 | 3837 ± 304 / 4084 ± 213 |
| Lsd Hough Switched Auto | 59.31 ± 7.99 / 61.80 ± 7.06 | 893.7 ± 29.6 / 888.1 ± 26.4 | 4040 ± 111 / 4153 ± 170 |

- **`LsdEL` and `LsdEP`** take 1.5 to 1.8 times as long on one CPU thread as with the
  GPU's edges at 1080p, and 1.2 to 1.8 times at 4K. Against the edge source on all cores
  the GPU wins nothing reliably: they are on a par at 1080p, and at 4K one of the two runs
  is faster and the other slower.
- **`LsdHoughP` and `LsdHough`** gain at most 8 % of one thread's time: nearly all of it
  goes into OpenCV's Hough transform and the tracing, which stay on the CPU. Against the
  edge source on all cores the GPU wins at no size reliably.
- **At 0.15 MP** the GPU's edges save nothing reliably: all four detectors are faster
  with the edge source on all cores, and `LsdEL` and `LsdEP` were slower than on one
  thread in the second run.
- **The GPU rows of `LsdEL` and `LsdEP` do not repeat** at 0.15 MP and at 4K, where two
  runs differ by up to 42 %, though each `Cuda` row at 4K has a small spread of its own.
  The card's clock is the likely cause, though no measurement ties it to a row: during the calibration the card
  was in its fast state P2 for 81 to 86 % of the samples, at about 1940 MHz, and during
  these runs for 25 to 33 %, at no more than 1569 MHz, since it idles while the CPU
  traces and fits. Whatever the cause, the calibration, whose passes follow one another,
  promises more at small sizes than a detector gets.

Tracing and fitting stay on one CPU thread and take about 25 ms of `LsdEL` at 1080p, its
58 ms less the 34 ms of the CPU's edge source, which bounds what a faster edge source can
save. The [line chains](#the-line-chains-beside-lsdcc) move those steps to the device too.

The times are those of commit 8722658. After it, the linking of the CPU and of the GPU
began to follow edge pixels of direction 0, and the tracing of a Hough line to search
across the line, so all rows of `LsdHoughP` and `LsdHough` may differ today.

### oxygen: the line chain detector

`LsdChains` with its default settings on the same card and build, measured on
2026-12-23, from the image in host memory to the segments there, on images of random
strokes under weak noise, one stroke per 4000 pixels. The CPU form runs on OpenCV's
12 threads, `LsdCC` on one. The GPU finds the CPU's segments, up to the rounding of
the fit, on Linux and natively on Windows (the `DeviceMatchesCpu` case of
`test_lsd_chains`).

`bench_lsd_chains`, medians of 5 repetitions:

| System | Image | Segments, `LsdChains` / `LsdCC` | `LsdCC` | `LsdChains`, CPU | `LsdChains`, GPU | `LsdCC` time / GPU time | CPU time / GPU time |
|---|---|---|---|---|---|---|---|
| Linux | 640x480 | 359 / 407 | 7.98 ms | 6.58 ms | 5.46 ms | 1.5 | 1.2 |
| Linux | 1920x1080 | 2478 / 2923 | 58.0 ms | 39.9 ms | 7.75 ms | 7.5 | 5.1 |
| Linux | 3840x2160 | 10207 / 11689 | 248 ms | 189 ms | 18.8 ms | 13.2 | 10.1 |
| Windows | 640x480 | 359 / 407 | 7.41 ms | 6.67 ms | 3.42 ms | 2.2 | 2.0 |
| Windows | 1920x1080 | 2478 / 2923 | 52.5 ms | 38.4 ms | 6.35 ms | 8.3 | 6.0 |
| Windows | 3840x2160 | 10207 / 11689 | 216 ms | 153 ms | 18.0 ms | 12.0 | 8.5 |

On Linux the GPU's times vary between repetitions: their coefficient of variation is
32 percent at 640x480, 10 at 1920x1080 and 15 at 3840x2160.

The operation of an `lsfm_gpu_calibrate` run on Linux, medians of 9 repetitions, is in
[oxygen-gtx1060-lsd-chains.json](calibration/oxygen-gtx1060-lsd-chains.json). The GPU
wins from 307200 pixels (640x480), and so it did in a second run. Single GPU samples
jump there too, for a reason that is not known: at 1920x1080 this run gives 15.0 ms and
the second one 8.3. The default `min_pixels` of 76800 is too low for the detector:
without a calibration, `auto` takes the GPU from 320x240 on, where it was 2 ms slower
than the CPU, and in the second run 9 ms.

### oxygen: line segments at a camera's rate

`measure_line_stream` on the same card and build, measured on 2026-12-23: a
`LineStream` with its default settings gets a frame every 33.3 ms, 600 times, and the
time runs from the call of `push` to the segments. The frames show a moving scene of
random strokes under weak noise, with 2571 segments at 1920x1080 and 10260 at
3840x2160. Milliseconds, the lowest and the highest value of three runs:

| System | Image | Median | 95th percentile | 99th percentile | Largest | Median of `push` |
|---|---|---|---|---|---|---|
| Linux | 1920x1080 | 7.87 - 15.4 | 15.0 - 16.6 | 15.4 - 20.1 | 16.1 - 28.6 | 0.27 - 0.29 |
| Linux | 3840x2160 | 19.2 - 19.4 | 20.0 - 25.4 | 25.0 - 25.5 | 25.3 - 26.6 | 1.01 - 1.04 |
| Windows | 1920x1080 | 6.99 - 8.93 | 7.85 - 10.4 | 8.36 - 19.5 | 8.69 - 23.3 | 0.16 |
| Windows | 3840x2160 | 18.2 - 18.7 | 18.9 - 19.3 | 19.3 - 19.7 | 19.8 - 20.8 | 0.53 |

- The GPU keeps up with 30 frames per second at both sizes: no frame was dropped once
  the kernels were compiled. The CPU does not at 1920x1080: with a median of 63.5 ms on
  Linux and 59.6 ms on Windows it dropped 53 and 43 of 300 frames.
- The budget for line detection is 20 ms from a frame to its segments, for 95 of 100
  frames of 1920x1080 at 30 per second. It leaves 13 ms of the frame's 33 for what reads
  the segments. The slowest run above takes 16.6 ms.
- At 1920x1080 the times follow the card's clock. The card is busy for about 15 percent
  of the time, and the driver sometimes lowers its clock from 1569 MHz to between 911
  and 1063 within a run. The Linux run with the median of 7.87 ms stayed at 1569 MHz,
  the one with 15.4 ms ran mostly at 974. At 3840x2160 the clock stayed near 1950 MHz.
- The first run of the build on Linux dropped 187 of its 600 frames, and the first run
  at 3840x2160 dropped 66, while the driver compiled the kernels. The command now detects
  one frame before the camera starts, and a program should do the same.
- With `--depth 1` no frame was dropped at 1920x1080 either: at this rate the card is
  done before the next frame comes.

`bench_line_stream` feeds the stream without a pause. Medians of 5 repetitions on the
GPU, in milliseconds per frame:

| System | Image | `LsdChains` | Stream, one frame at a time | Stream, the next frame always waiting |
|---|---|---|---|---|
| Linux | 1920x1080 | 7.30 | 7.67 | 7.18 |
| Linux | 3840x2160 | 18.4 | 19.1 | 17.9 |
| Windows | 1920x1080 | 7.29 | 6.46 | 6.16 |
| Windows | 3840x2160 | 18.1 | 19.6 | 17.3 |

The upload beside the detection saves 0.3 to 0.5 ms per frame at 1920x1080 and 1.2 to
2.3 ms at 3840x2160, against one frame at a time. The 1920x1080 rows vary by up to 22
percent between repetitions, so their order means little. What a program gains above
all is its own thread: `push` returns after 0.2 to 1 ms.

`GPU Lsd Chains`, on 2026-12-23 on Linux with the images, the 10 runs per image and the
statistics of the table of `GPU Lsd` above; ms, two runs of the benchmark per cell. CI
jobs of another project ran on the machine, during part of the first run and all of the
second:

| Task | BSDS500 | 1920x1080 | 3840x2160 |
|---|---|---|---|
| Lsd CC CPU ST | 4.03 ± 0.60 / 4.16 ± 0.40 | 65.22 ± 0.33 / 65.62 ± 0.89 | 279.4 ± 18.9 / 266.4 ± 8.3 |
| Lsd Chains CPU ST | 4.90 ± 0.84 / 4.78 ± 0.32 | 78.12 ± 0.75 / 91.51 ± 10.61 | 367.1 ± 7.5 / 350.7 ± 19.5 |
| Lsd Chains CPU MT | 3.57 ± 0.76 / 3.54 ± 0.33 | 40.54 ± 1.74 / 42.14 ± 2.68 | 196.7 ± 6.5 / 202.9 ± 24.0 |
| Lsd Chains Cuda | 8.21 ± 3.67 / 6.35 ± 3.36 | 7.74 ± 0.14 / 16.75 ± 0.76 | 16.6 ± 0.2 / 23.8 ± 2.2 |
| Lsd Chains Auto | 7.37 ± 3.78 / 7.11 ± 3.65 | 14.45 ± 3.25 / 12.22 ± 4.18 | 19.7 ± 3.7 / 18.3 ± 0.7 |

- **At 1080p and 4K** the GPU is ahead of every CPU row, in these runs and in two more
  beside a CI job, where it took 8.0 and 8.3 ms at 1080p and 16.7 and 19.2 at 4K.
- **At 0.15 MP** the CPU on all cores has the lower mean in all four runs, as the
  calibration says. Mode `auto` takes the GPU there without a calibration.
- **The GPU's time jumps** by 7 to 9 ms, mostly for all 10 runs of an image: one of
  BSDS500 takes about 4 ms or 11 to 14. In two of the four runs the card's clock stayed
  at 1974 MHz in every sample and the jumps came all the same, so the clock is not their
  cause here. The cause is not known.

### oxygen: the descriptors of a camera's line segments

The runs of `measure_line_stream` above again, with and without `--descriptors 9x7` in
turn, on the same card and build, measured on 2026-12-23. The time runs from the call of
`push` to the segments or, with descriptors, to the LBD descriptor of each of the 2571
segments at 1920x1080 or 10260 at 3840x2160. CI jobs ran on the machine's CPU all the
time, so compare the rows with one another and not with the table above. Milliseconds,
the lowest and the highest value of three runs; on Linux each run was made four times
and the one beside the least other CPU load counts:

| System | Image | Descriptors | Median | 95th percentile | 99th percentile | Largest |
|---|---|---|---|---|---|---|
| Linux | 1920x1080 | no | 8.21 - 9.91 | 9.29 - 17.8 | 15.3 - 21.2 | 16.1 - 29.4 |
| Linux | 1920x1080 | yes | 10.4 - 11.3 | 18.2 - 18.3 | 19.8 - 23.6 | 21.5 - 32.1 |
| Linux | 3840x2160 | no | 20.1 - 20.2 | 26.3 - 26.6 | 27.1 - 28.0 | 28.9 - 29.7 |
| Linux | 3840x2160 | yes | 25.6 - 26.0 | 31.7 - 32.6 | 33.7 - 34.4 | 36.2 - 39.3 |
| Windows | 1920x1080 | no | 9.75 - 9.98 | 11.3 - 12.0 | 13.0 - 21.6 | 21.7 - 25.3 |
| Windows | 1920x1080 | yes | 9.93 - 11.1 | 11.1 - 12.9 | 12.4 - 14.0 | 13.7 - 15.7 |
| Windows | 3840x2160 | no | 19.8 - 20.2 | 21.1 - 21.8 | 22.1 - 22.6 | 22.9 - 23.6 |
| Windows | 3840x2160 | yes | 25.3 - 27.1 | 26.8 - 29.0 | 27.7 - 30.5 | 28.6 - 32.1 |

- The descriptors add about 2 ms per frame at 1920x1080 and 6 to 7 ms at 3840x2160.
  Take the first from the Linux rows: on Windows the card happened to run at about
  1000 MHz in the runs without descriptors and at 1569 MHz in those with them, which
  hides most of the difference.
- At 1920x1080 the segments and their descriptors together stay within the 20 ms of the
  line detection for 95 of 100 frames, so 13 ms are left for matching them.
- At 3840x2160 with descriptors, more than 1 of 100 frames took longer than the 33.3 ms
  between two frames on Linux, and none on Windows. A second frame in the stream absorbs
  that: none of these runs dropped one. Beside a CI job on more than three cores,
  another run on Linux dropped 2 of 600.

### ZBook: RTX A3000 Laptop, CUDA 12.9

RTX A3000 Laptop 6 GB (Ampere, compute capability 8.6), driver 580.196.07,
CUDA 12.9.86, i7-11850H (8 cores, 16 threads), Ubuntu 22.04.5, GCC 11.4, `-c opt`,
on mains power in the "balanced" platform profile with the powersave CPU
governor. `test_cuda` passes all 5 cases in the default build and in a native
`sm_86` build (`--@@rules_cuda+//cuda:archs=sm_86`). The default build's first
Gaussian test took 14.5 s while the driver compiled the PTX; the native build
took 0.12 s. The benchmark ran `-r 50 -co -f GPU` in both builds.

Mean time per frame in ms, default build / `sm_86` build, as in the table above:

| Task | BSDS500 | 1920x1080 | 3840x2160 |
|---|---|---|---|
| Conv CPU ST 3 | 0.13 / 0.12 | 1.61 / 1.44 | 6.83 / 6.17 |
| Conv CPU MT 3 | 0.05 / 0.04 | 0.49 / 0.28 | 1.44 / 1.11 |
| Conv Cuda 3 | 0.15 / 0.14 | 0.62 / 0.55 | 1.75 / 2.11 |
| Conv Cuda NT 3 | 0.02 / 0.02 | 0.11 / 0.11 | 0.36 / 0.36 |
| Conv CPU ST 7 | 0.71 / 0.69 | 9.90 / 8.08 | 38.07 / 33.00 |
| Conv CPU MT 7 | 0.21 / 0.16 | 2.29 / 1.56 | 7.85 / 6.17 |
| Conv Cuda 7 | 0.15 / 0.13 | 0.53 / 0.66 | 1.75 / 2.19 |
| Conv Cuda NT 7 | 0.02 / 0.02 | 0.13 / 0.13 | 0.42 / 0.42 |
| Conv CPU ST 15 | 1.47 / 1.43 | 18.55 / 16.11 | 72.57 / 64.27 |
| Conv CPU MT 15 | 0.50 / 0.41 | 4.60 / 3.31 | 14.78 / 12.42 |
| Conv Cuda 15 | 0.15 / 0.14 | 0.59 / 0.70 | 2.03 / 2.39 |
| Conv Cuda NT 15 | 0.03 / 0.03 | 0.21 / 0.21 | 0.75 / 0.75 |
| Conv CPU ST 31 | 3.36 / 3.26 | 37.94 / 33.01 | 140.86 / 128.72 |
| Conv CPU MT 31 | 1.54 / 1.26 | 10.51 / 8.00 | 31.59 / 27.29 |
| Conv Cuda 31 | 0.17 / 0.15 | 0.78 / 0.93 | 2.70 / 3.11 |
| Conv Cuda NT 31 | 0.05 / 0.05 | 0.39 / 0.39 | 1.43 / 1.42 |
| FFT CPU ST | 3.24 / 3.27 | 50.27 / 41.14 | 208.58 / 166.60 |
| FFT CPU MT | 1.07 / 0.99 | 15.77 / 14.78 | 63.31 / 65.62 |
| FFT Cuda | 0.42 / 0.48 | 3.06 / 3.36 | 34.88 / 40.71 |
| FFT Cuda NT | 0.16 / 0.16 | 0.57 / 0.56 | 1.70 / 1.69 |
| Gradient CPU ST | 0.64 / 0.46 | 8.98 / 6.28 | 40.80 / 29.91 |
| Gradient CPU MT | 0.21 / 0.20 | 1.79 / 1.84 | 8.74 / 7.68 |
| Gradient Cuda | 0.34 / 0.34 | 1.98 / 1.90 | 7.37 / 7.24 |
| Gradient Cuda NT | 0.04 / 0.04 | 0.26 / 0.26 | 0.97 / 0.99 |

The two runs differ more than the builds do: the CPU rows came out 10 to 30 %
faster in the second run (Gradient CPU ST at 3840x2160: 40.8 against 29.9 ms)
although the CPU code is the same, which points to the powersave governor, heat
and a virus scanner using CPU during the first run; the GPU rows that include
the transfer moved by up to 20 % at 3840x2160. The `NT` rows agree within 1 %,
so the native build shows no consistent difference here either.

### ZBook: CUDA 13.0 beside CUDA 12.9

CUDA 13.0.88 builds for compute capability 8.6 with
`--@opencv//:cuda_arch=86 --@@rules_cuda+//cuda:archs=sm_86`, after OpenCV's
`cuda_info.cpp` was patched: OpenCV 4.12.0 read `cudaDeviceProp` members
(`clockRate`, `memoryClockRate`, `kernelExecTimeoutEnabled`, `computeMode`,
`maxTexture1DLinear` and `deviceOverlap`) that CUDA 13 removed. `test_cuda`
passes all 5 cases with CUDA 13.0 and again with CUDA 12.9 and the patch.
A CUDA 13 build without the architecture flags does not build, since CUDA 13
cannot compile for compute capability below 7.5.

Mean time per frame in ms, native `sm_86` builds, CUDA 12.9 / CUDA 13.0, same
benchmark and laptop as above:

| Task | BSDS500 | 1920x1080 | 3840x2160 |
|---|---|---|---|
| Conv CPU ST 3 | 0.12 / 0.15 | 1.44 / 1.93 | 6.17 / 6.61 |
| Conv CPU MT 3 | 0.04 / 0.05 | 0.28 / 0.50 | 1.11 / 1.50 |
| Conv Cuda 3 | 0.14 / 0.17 | 0.55 / 0.50 | 2.11 / 1.85 |
| Conv Cuda NT 3 | 0.02 / 0.03 | 0.11 / 0.11 | 0.36 / 0.39 |
| Conv CPU ST 7 | 0.69 / 0.84 | 8.08 / 9.37 | 33.00 / 38.40 |
| Conv CPU MT 7 | 0.16 / 0.26 | 1.56 / 2.77 | 6.17 / 7.98 |
| Conv Cuda 7 | 0.13 / 0.18 | 0.66 / 0.52 | 2.19 / 1.98 |
| Conv Cuda NT 7 | 0.02 / 0.03 | 0.13 / 0.13 | 0.42 / 0.48 |
| Conv CPU ST 15 | 1.43 / 1.76 | 16.11 / 18.70 | 64.27 / 77.81 |
| Conv CPU MT 15 | 0.41 / 0.63 | 3.31 / 5.53 | 12.42 / 14.95 |
| Conv Cuda 15 | 0.14 / 0.18 | 0.70 / 0.60 | 2.39 / 2.33 |
| Conv Cuda NT 15 | 0.03 / 0.04 | 0.21 / 0.22 | 0.75 / 0.82 |
| Conv CPU ST 31 | 3.26 / 4.00 | 33.01 / 38.55 | 128.72 / 155.57 |
| Conv CPU MT 31 | 1.26 / 1.88 | 8.00 / 12.43 | 27.29 / 30.09 |
| Conv Cuda 31 | 0.15 / 0.20 | 0.93 / 0.78 | 3.11 / 3.06 |
| Conv Cuda NT 31 | 0.05 / 0.06 | 0.39 / 0.42 | 1.42 / 1.51 |
| FFT CPU ST | 3.27 / 3.59 | 41.14 / 55.66 | 166.60 / 228.28 |
| FFT CPU MT | 0.99 / 1.21 | 14.78 / 18.59 | 65.62 / 71.07 |
| FFT Cuda | 0.48 / 0.45 | 3.36 / 3.44 | 40.71 / 37.43 |
| FFT Cuda NT | 0.16 / 0.16 | 0.56 / 0.61 | 1.69 / 1.82 |
| Gradient CPU ST | 0.46 / 0.44 | 6.28 / 5.92 | 29.91 / 25.59 |
| Gradient CPU MT | 0.20 / 0.16 | 1.84 / 1.23 | 7.68 / 7.35 |
| Gradient Cuda | 0.34 / 0.38 | 1.90 / 2.57 | 7.24 / 9.64 |
| Gradient Cuda NT | 0.04 / 0.05 | 0.26 / 0.27 | 0.97 / 0.98 |

The `NT` rows, which hold the kernels alone, differ by 0 to 10 % between the two
toolkits, so CUDA 13 shows no consistent speed difference here. The CPU rows,
which CUDA cannot affect, are 10 to 40 % slower in the CUDA 13 run, as the
laptop's state (heat, the balanced power profile, a virus scanner) moved between
the runs: compare rows within one run, and rerun both builds back to back with
the performance profile for figures to quote.

### ZBook: the calibration of the switched gradient

`lsfm_gpu_calibrate` on the RTX A3000 above with CUDA 13.0.88 (driver
580.196.07, a native `sm_86` build, `-c opt`, on mains power, powersave CPU
governor), measured on 2026-12-22 with 9 repetitions. The cells read as in
oxygen's table: CPU / GPU in ms, copies included, the CPU being the library's
single-threaded gradient. Two runs are combined: `zbook-a3000-0.15-8MP.json` in
[calibration/](calibration/) is the default sweep, `zbook-a3000-small.json` a
run with `--sizes 64x64,128x128,160x120,256x256,320x240,512x384`. A size in both
shows the default sweep. All tests of `//libs/gpu` pass on this machine,
`DeviceMatchesCpu` among them, with no device case skipped.

| Pixels | sobel.3 | scharr.3 | sobel.7 | gaussian.7 |
|---|---|---|---|---|
| 4096 | 0.10 / 0.11 | 0.09 / 0.11 | 0.13 / 0.11 | 0.10 / 0.12 |
| 16384 | 0.42 / 0.13 | 0.47 / 0.15 | 0.44 / 0.13 | 0.42 / 0.13 |
| 19200 | 0.60 / 0.17 | 0.67 / 0.15 | 0.69 / 0.16 | 0.67 / 0.17 |
| 65536 | 1.78 / 0.20 | 2.00 / 0.22 | 1.93 / 0.22 | 1.88 / 0.22 |
| 76800 | 2.35 / 0.26 | 2.31 / 0.24 | 2.85 / 0.28 | 2.71 / 0.25 |
| 153600 | 4.42 / 0.39 | 4.64 / 0.38 | 5.63 / 0.40 | 5.54 / 0.41 |
| 196608 | 5.09 / 0.67 | 5.43 / 0.59 | 5.69 / 0.44 | 5.93 / 0.50 |
| 307200 | 9.22 / 0.67 | 9.19 / 0.66 | 11.61 / 0.68 | 11.04 / 0.68 |
| 786432 | 24.95 / 1.65 | 24.93 / 1.43 | 30.20 / 1.47 | 28.22 / 1.48 |
| 921600 | 29.71 / 1.89 | 29.28 / 1.69 | 35.14 / 1.68 | 33.90 / 1.65 |
| 2073600 | 68.18 / 3.93 | 69.90 / 3.39 | 80.63 / 3.45 | 77.80 / 3.44 |
| 3686400 | 122.23 / 6.73 | 123.88 / 5.78 | 143.59 / 5.87 | 142.87 / 6.36 |
| 8294400 | 277.50 / 15.60 | 279.38 / 12.95 | 306.59 / 13.03 | 305.59 / 12.97 |

The GPU wins from 16 384 pixels (128x128) for all four gradients, and from 4096
for sobel.7. The two runs differ by up to about 40 % on the CPU side (sobel.3 at
19 200 pixels: 0.60 against 0.43 ms), most likely because the default sweep
started right after the build, under load; the GPU's lead at 16 384 pixels is a factor of three.

### ZBook: the frequency-domain operators

`GPU Frequency` in the same build, 10 runs per image: mean and standard deviation
per frame in ms, over five BSDS500 images (0.15 MP) and the two synthetic frames.
ETH3D was measured later, further below. No calibration file was loaded, so `Switched Auto`
used the default threshold of that time, 4,000,000 pixels.

| Task | BSDS500 | 1920x1080 | 3840x2160 |
|---|---|---|---|
| QuadratureLGF CPU ST | 10.40 ± 0.75 | 157.99 ± 5.53 | 651.3 ± 16.5 |
| QuadratureLGF CPU MT | 3.30 ± 0.09 | 52.43 ± 0.83 | 231.2 ± 5.7 |
| QuadratureLGF Switched CPU | 10.32 ± 0.72 | 152.40 ± 4.24 | 636.3 ± 23.0 |
| QuadratureLGF Switched Cuda | 0.71 ± 0.18 | 6.14 ± 0.82 | 21.7 ± 1.4 |
| QuadratureLGF Switched Auto | 10.39 ± 0.63 | 150.87 ± 4.79 | 22.3 ± 1.9 |
| PCLgf CPU ST | 35.10 ± 1.33 | 581.94 ± 8.66 | 2495.1 ± 23.5 |
| PCLgf CPU MT | 11.46 ± 0.58 | 181.98 ± 1.58 | 787.6 ± 12.7 |
| PCLgf Switched CPU | 35.28 ± 1.60 | 571.78 ± 7.26 | 2486.0 ± 15.1 |
| PCLgf Switched Cuda | 2.85 ± 0.45 | 32.13 ± 1.17 | 136.8 ± 1.9 |
| PCLgf Switched Auto | 35.03 ± 1.19 | 585.24 ± 7.90 | 138.5 ± 2.9 |
| PCSqf CPU ST | 35.72 ± 1.21 | 583.56 ± 9.28 | 2487.0 ± 17.3 |
| PCSqf CPU MT | 11.23 ± 0.39 | 177.15 ± 2.18 | 777.8 ± 9.0 |
| PCSqf Switched CPU | 35.73 ± 1.48 | 587.97 ± 11.97 | 2541.5 ± 14.3 |
| PCSqf Switched Cuda | 2.77 ± 0.49 | 28.27 ± 0.95 | 144.6 ± 3.2 |
| PCSqf Switched Auto | 35.68 ± 1.69 | 583.21 ± 9.87 | 142.8 ± 3.1 |

- The GPU, transfers included, is faster than the multi-threaded CPU at every
  size measured: the quadrature filter by a factor of 4.6 at 0.15 MP, 8.5 at
  1080p and 10.6 at 4K, and phase congruency by 4.0 to 6.3.
- At 1080p the quadrature filter takes 6 ms and phase congruency 28 to 32 ms,
  about the length of a 30 Hz frame.

The same calibration runs as above, CPU / GPU in ms, the CPU being the
single-threaded CPU class:

| Pixels | quadrature_lgf.1 | pc_lgf.4 | pc_sqf.4 |
|---|---|---|---|
| 4096 | 0.29 / 0.18 | 0.64 / 0.75 | 0.60 / 0.75 |
| 16384 | 1.59 / 0.26 | 3.37 / 0.89 | 3.07 / 0.91 |
| 19200 | 2.08 / 0.26 | 5.23 / 1.08 | 3.84 / 0.96 |
| 65536 | 5.17 / 0.41 | 11.95 / 2.01 | 11.34 / 1.64 |
| 76800 | 8.34 / 0.54 | 21.21 / 2.50 | 15.25 / 2.32 |
| 153600 | 18.80 / 0.83 | 43.86 / 3.56 | 34.35 / 3.60 |
| 196608 | 18.56 / 1.14 | 48.25 / 4.23 | 48.34 / 4.52 |
| 307200 | 42.56 / 1.50 | 96.92 / 6.23 | 79.31 / 6.69 |
| 786432 | 99.55 / 3.49 | 234.75 / 14.30 | 194.38 / 16.07 |
| 921600 | 121.75 / 4.01 | 293.81 / 18.89 | 246.22 / 18.36 |
| 2073600 | 303.23 / 9.46 | 794.20 / 42.57 | 644.88 / 60.95 |
| 3686400 | 567.65 / 15.13 | 1380.39 / 106.26 | 1143.72 / 103.39 |
| 8294400 | 1313.11 / 81.78 | 3400.18 / 230.39 | 2900.07 / 229.01 |

The GPU wins from 4096 pixels, the smallest size measured, for the quadrature
filter and from 16 384 for phase congruency.

### ZBook: descriptor matching

`SwitchedMatcher` in the same build, set up as on oxygen: n query against n
candidate descriptors of 72 values, `k` = 2, copies included, the CPU matcher on
one thread.

`bench_matcher`, means of 3 repetitions:

| n | CPU | GPU | CPU time / GPU time |
|---|---|---|---|
| 1000 | 147 ms | 0.770 ms | 191 |
| 4000 | 2621 ms | 5.80 ms | 452 |
| 10000 | 17889 ms | 28.0 ms | 639 |

`lsfm_gpu_calibrate`, the default sweep's matching operation:

| n | Pairs | CPU | GPU |
|---|---|---|---|
| 50 | 2500 | 0.301 ms | 0.0592 ms |
| 100 | 10000 | 1.18 ms | 0.0941 ms |
| 250 | 62500 | 8.51 ms | 0.193 ms |
| 500 | 250000 | 35.7 ms | 0.319 ms |
| 1000 | 1000000 | 150 ms | 0.714 ms |
| 2000 | 4000000 | 634 ms | 2.31 ms |
| 4000 | 16000000 | 2634 ms | 6.22 ms |

The GPU is faster at every size measured, as on the GTX 1060.

### ZBook: the descriptors and the line filters

The RTX A3000 above with CUDA 13.0.88 (driver 580.196.07, a native `sm_86` build,
`-c opt`, on mains power, "balanced" platform profile, powersave CPU governor),
measured on 2026-12-28 with no other process on the card. The set-up of each
benchmark is oxygen's, with the CPU path on one thread. The card's memory clock was
5501 MHz in every run. Earlier that day it stayed at 810 MHz under load, with a
power limit of 35 W instead of 80 W, until a restart, and the line stream took 4 to
9 times as long: check `nvidia-smi --query-gpu=pstate,clocks.mem --format=csv` under
load before quoting times from this machine. All tests of `//libs/gpu`,
`//libs/gpu/python:test_le_gpu` and the CUDA tests of this folder pass with
`LSFM_REQUIRE_CUDA_DEVICE=1`; only cases that need a machine without a device are
skipped.

`bench_lbd` (the LBD descriptor, 9 bands of 7 rows), medians of 3 repetitions:

| Lines | CPU | GPU | CPU time / GPU time |
|---|---|---|---|
| 1000 | 151 ms | 1.46 ms | 103 |
| 4000 | 664 ms | 3.76 ms | 177 |
| 10000 | 1538 ms | 7.71 ms | 199 |

`bench_lr_descriptor` (the left-right descriptor), medians of 3 repetitions:

| Lines | CPU | GPU | CPU time / GPU time |
|---|---|---|---|
| 1000 | 9.14 ms | 1.36 ms | 6.7 |
| 4000 | 34.8 ms | 1.93 ms | 18 |
| 10000 | 87.6 ms | 3.40 ms | 26 |

`bench_line_filter`, medians of 3 repetitions:

| Filter | Lines per side | Pairs kept | CPU | GPU |
|---|---|---|---|---|
| Stereo | 300 | 836 | 0.058 ms | 0.061 ms |
| Stereo | 1000 | 8983 | 0.933 ms | 0.197 ms |
| Stereo | 2000 | 35530 | 3.72 ms | 0.417 ms |
| Stereo | 4000 | 142469 | 14.8 ms | 1.32 ms |
| Stereo | 10000 | 892645 | 96.9 ms | 6.40 ms |
| Motion | 300 | 128 | 0.386 ms | 0.143 ms |
| Motion | 1000 | 1599 | 1.89 ms | 0.496 ms |
| Motion | 2000 | 6409 | 5.12 ms | 1.57 ms |
| Motion | 4000 | 25332 | 15.7 ms | 4.41 ms |
| Motion | 10000 | 159585 | 78.0 ms | 19.9 ms |

### ZBook: the calibration of all switched operations

One `lsfm_gpu_calibrate` run in the same build, medians of 9 repetitions, is in
[zbook-a3000-all.json](calibration/zbook-a3000-all.json). The smallest size at
which the GPU wins, from this one run:

| Operation | The GPU wins from |
|---|---|
| `edges.scharr.3` | 19200 pixels |
| `edges.sobel.3` | 19200 pixels |
| `edges.sobel.3.laplace.3` | 19200 pixels |
| `filter.motion` | 2500 line pairs |
| `filter.stereo` | 62500 line pairs |
| `frequency.pc_lgf.4` | 19200 pixels |
| `frequency.pc_sqf.4` | 19200 pixels |
| `frequency.quadrature_lgf.1` | 19200 pixels |
| `gradient.gaussian.7` | 19200 pixels |
| `gradient.scharr.3` | 19200 pixels |
| `gradient.sobel.3` | 19200 pixels |
| `gradient.sobel.7` | 19200 pixels |
| `lbd.9x7` | 286272 sampled pixels |
| `lr.grad_img` | 40516 sampled positions |
| `lsd.chains` | 76800 pixels |
| `match.l2.72` | 2500 descriptor pairs |
| `match.motion` | 62500 line pairs |
| `match.stereo` | 62500 line pairs |

The edge sources of the run, CPU / GPU in ms, the CPU on one thread:

| Pixels | edges.sobel.3 | edges.scharr.3 | edges.sobel.3.laplace.3 |
|---|---|---|---|
| 19200 | 0.35 / 0.10 | 0.33 / 0.09 | 0.34 / 0.17 |
| 76800 | 1.24 / 0.16 | 1.35 / 0.16 | 1.16 / 0.25 |
| 153600 | 2.45 / 0.26 | 2.60 / 0.26 | 2.23 / 0.43 |
| 307200 | 5.10 / 0.44 | 5.19 / 0.46 | 5.12 / 0.65 |
| 786432 | 12.87 / 1.09 | 14.34 / 1.03 | 12.21 / 1.44 |
| 921600 | 15.41 / 1.20 | 16.67 / 1.18 | 15.17 / 1.64 |
| 2073600 | 36.00 / 2.53 | 38.05 / 2.51 | 35.80 / 3.58 |
| 3686400 | 64.87 / 4.19 | 70.18 / 4.13 | 63.82 / 6.31 |
| 8294400 | 147.06 / 10.28 | 155.99 / 10.20 | 145.54 / 14.52 |

### ZBook: the line detectors

`GPU Lsd` and `GPU Lsd Chains` in the same build, 10 runs per image, no calibration
file loaded, in ms, on 100007, 100039, 100099, 10081 and 101027 of BSDS500
(0.15 MP) and the two synthetic frames. The BSDS500 column is the average of the
five images' means and of their standard deviations. ETH3D was not measured here.

`GPU Lsd`:

| Task | BSDS500 | 1920x1080 | 3840x2160 |
|---|---|---|---|
| Lsd EL CPU ST | 3.89 ± 0.37 | 60.62 ± 5.29 | 234.6 ± 3.0 |
| Lsd EL CPU MT | 2.69 ± 0.10 | 37.45 ± 0.84 | 126.3 ± 5.0 |
| Lsd EL Switched CPU | 3.99 ± 0.31 | 59.33 ± 0.70 | 231.2 ± 2.5 |
| Lsd EL Switched Cuda | 2.36 ± 0.39 | 31.07 ± 0.93 | 113.7 ± 1.9 |
| Lsd EL Switched Auto | 2.26 ± 0.32 | 31.78 ± 0.53 | 115.0 ± 2.5 |
| Lsd EP CPU ST | 4.33 ± 0.29 | 69.57 ± 2.06 | 273.1 ± 2.5 |
| Lsd EP CPU MT | 3.40 ± 0.18 | 47.04 ± 0.84 | 162.5 ± 4.7 |
| Lsd EP Switched CPU | 4.13 ± 0.35 | 70.87 ± 4.15 | 265.8 ± 4.4 |
| Lsd EP Switched Cuda | 2.59 ± 0.35 | 41.42 ± 0.82 | 152.1 ± 4.0 |
| Lsd EP Switched Auto | 2.77 ± 0.40 | 41.73 ± 1.35 | 151.4 ± 3.2 |
| Lsd HoughP CPU ST | 28.44 ± 1.20 | 417.59 ± 10.65 | 1732.0 ± 33.6 |
| Lsd HoughP CPU MT | 27.45 ± 1.11 | 383.62 ± 6.92 | 1622.1 ± 10.4 |
| Lsd HoughP Switched CPU | 28.47 ± 0.91 | 413.93 ± 12.02 | 1729.4 ± 28.8 |
| Lsd HoughP Switched Cuda | 26.58 ± 1.01 | 368.62 ± 4.30 | 1568.7 ± 20.4 |
| Lsd HoughP Switched Auto | 26.27 ± 1.06 | 375.25 ± 6.32 | 1563.4 ± 9.0 |
| Lsd Hough CPU ST | 77.98 ± 2.53 | 1124.72 ± 15.94 | 4439.1 ± 34.9 |
| Lsd Hough CPU MT | 76.04 ± 2.53 | 1049.24 ± 6.78 | 4123.7 ± 45.6 |
| Lsd Hough Switched CPU | 78.34 ± 1.98 | 1111.99 ± 5.50 | 4438.6 ± 44.4 |
| Lsd Hough Switched Cuda | 76.38 ± 2.17 | 1086.58 ± 7.87 | 4300.7 ± 18.7 |
| Lsd Hough Switched Auto | 75.81 ± 1.79 | 1087.53 ± 5.24 | 4310.3 ± 12.6 |

`GPU Lsd Chains`:

| Task | BSDS500 | 1920x1080 | 3840x2160 |
|---|---|---|---|
| Lsd CC CPU ST | 4.39 ± 0.33 | 70.02 ± 3.27 | 299.7 ± 1.5 |
| Lsd Chains CPU ST | 5.38 ± 0.44 | 84.22 ± 0.75 | 362.2 ± 14.7 |
| Lsd Chains CPU MT | 3.87 ± 0.16 | 44.56 ± 2.41 | 194.8 ± 2.9 |
| Lsd Chains Cuda | 0.75 ± 0.03 | 2.61 ± 0.07 | 7.3 ± 0.2 |
| Lsd Chains Auto | 0.74 ± 0.02 | 2.55 ± 0.10 | 7.3 ± 0.2 |

`compare_line_chains --time 50`, medians of 50 calls with the default parameters, in
ms. `LsdCC` runs on one thread; the stages are those of the device:

| Frame | Segments | `LsdCC` | chains, CPU, all threads | chains, CPU, one thread | chains, GPU | edges | link | split | fit | download |
|---|---|---|---|---|---|---|---|---|---|---|
| 1920x1080 | 1678 | 56.10 | 48.77 | 84.31 | 2.58 | 0.75 | 1.42 | 0.27 | 0.06 | 0.11 |
| 3840x2160 | 5367 | 231.34 | 186.98 | 341.43 | 7.57 | 2.69 | 3.99 | 0.31 | 0.13 | 0.39 |

The same run with a gap search of 3 pixels and the corner rule:

| Frame | CPU, all threads | CPU, gaps and corners | GPU | GPU, gaps and corners |
|---|---|---|---|---|
| 1920x1080 | 48.77 | 58.69 | 2.58 | 2.77 |
| 3840x2160 | 186.98 | 222.50 | 7.57 | 8.39 |

### ZBook: line segments at a camera's rate

`measure_line_stream --mode cuda --fps 30 --frames 600` in the same build, set up as
on oxygen. Milliseconds from the call of `push` to the segments or, with
descriptors (`--descriptors 9x7`), to the LBD descriptor of each segment; runs with
and without them in turn. The lowest and the highest value of three runs:

| Image | Descriptors | Median | 95th percentile | 99th percentile | Largest | Median of `push` | Dropped |
|---|---|---|---|---|---|---|---|
| 1920x1080 | none | 3.10 - 3.12 | 3.33 - 3.34 | 3.41 - 3.42 | 3.47 - 4.71 | 0.45 - 0.48 | 0 |
| 1920x1080 | 9x7 | 4.41 - 4.43 | 4.69 - 4.73 | 4.91 - 4.99 | 5.42 - 5.92 | 0.45 - 0.46 | 0 |
| 3840x2160 | none | 9.14 - 11.04 | 9.42 - 11.28 | 9.55 - 11.42 | 9.76 - 11.95 | 0.98 - 1.76 | 0 |
| 3840x2160 | 9x7 | 13.11 - 16.15 | 13.55 - 16.43 | 13.85 - 16.74 | 15.06 - 18.37 | 0.99 - 1.79 | 0 |

- At 1920x1080 the segments, with or without their descriptors, stay within the 20 ms
  of the line detection for 95 of 100 frames, and at 3840x2160 too.
- The card ran at about 1485 MHz in these runs.

### ZBook: the frequency-domain operators on ETH3D photos

`GPU Frequency` on 2026-12-28 in the build of the sections above, after the restart, 10
runs per image, no calibration file loaded. Mean and standard deviation per image in ms.
The ETH3D column is the first photo (by file name) of each of the courtyard,
delivery_area and electro scenes, about 25.6 MP, and averages their three means and
deviations; the BSDS500 column averages the same five images as above. All columns are
from one run, so compare them with each other rather than with the table of 2026-12-22.

| Task | BSDS500 | 1920x1080 | 3840x2160 | ETH3D |
|---|---|---|---|---|
| QuadratureLGF CPU ST | 10.38 ± 0.66 | 158.39 ± 5.29 | 636.1 ± 20.7 | 2769 ± 20 |
| QuadratureLGF CPU MT | 3.33 ± 0.10 | 52.96 ± 0.94 | 232.1 ± 5.9 | 891 ± 14 |
| QuadratureLGF Switched CPU | 10.34 ± 0.65 | 153.05 ± 8.21 | 631.7 ± 17.7 | 2790 ± 23 |
| QuadratureLGF Switched Cuda | 0.66 ± 0.16 | 6.08 ± 0.40 | 45.1 ± 2.6 | 174 ± 5 |
| QuadratureLGF Switched Auto | 0.70 ± 0.18 | 6.34 ± 0.73 | 44.1 ± 3.3 | 174 ± 6 |
| PCLgf CPU ST | 36.17 ± 2.20 | 587.12 ± 13.23 | 2458.4 ± 13.6 | 10469 ± 61 |
| PCLgf CPU MT | 11.65 ± 0.28 | 181.81 ± 3.10 | 775.9 ± 9.9 | 2884 ± 28 |
| PCLgf Switched CPU | 35.60 ± 1.39 | 588.12 ± 16.07 | 2487.3 ± 13.6 | 10589 ± 45 |
| PCLgf Switched Cuda | 2.97 ± 0.34 | 32.03 ± 0.85 | 135.3 ± 2.4 | 554 ± 8 |
| PCLgf Switched Auto | 2.93 ± 0.40 | 31.81 ± 0.79 | 135.0 ± 2.3 | 551 ± 5 |
| PCSqf CPU ST | 35.79 ± 1.87 | 585.66 ± 15.98 | 2491.7 ± 7.6 | 10480 ± 64 |
| PCSqf CPU MT | 12.28 ± 0.70 | 177.23 ± 2.86 | 767.4 ± 14.2 | 2814 ± 36 |
| PCSqf Switched CPU | 36.45 ± 1.26 | 586.91 ± 9.32 | 2487.6 ± 17.0 | 10494 ± 39 |
| PCSqf Switched Cuda | 2.70 ± 0.31 | 28.43 ± 0.83 | 109.5 ± 2.6 | 522 ± 5 |
| PCSqf Switched Auto | 2.80 ± 0.38 | 27.74 ± 1.20 | 110.6 ± 3.8 | 520 ± 7 |

- The GPU ran every `Switched Cuda` task, on the ETH3D photos too: no cell is empty.
- On the ETH3D photos the GPU is 5.1 to 5.4 times as fast as the multi-threaded CPU,
  transfers included.
- `QuadratureLGF Switched Cuda` took 45 ms at 3840x2160, against 22 ms on 2026-12-22;
  the other GPU rows are faster than then or within their deviation of it. The cause was not
  examined.

### Where the GPU is ahead of the multi-threaded CPU

Read from the default-build means above and oxygen's, at the three sizes
measured: BSDS500 (0.15 MP), 1920x1080 (2.1 MP) and 3840x2160 (8.3 MP). "With
transfer" compares the `CPU MT` task with the `Cuda` task; "without" compares it
with the `Cuda NT` task. A crossover is only known to lie between two measured
sizes.

| Task | GTX 1060 with transfer | RTX A3000 with transfer | GTX 1060 without | RTX A3000 without |
|---|---|---|---|---|
| Conv 3x3 | CPU at every size | CPU at every size | CPU at 0.15 MP, GPU from 1080p | GPU at every size |
| Conv 7x7 | GPU from 1080p | GPU at every size | CPU at 0.15 MP, GPU from 1080p | GPU at every size |
| Conv 15x15 | GPU from 1080p | GPU at every size | GPU at every size | GPU at every size |
| Conv 31x31 | GPU at every size | GPU at every size | GPU at every size | GPU at every size |
| FFT | GPU from 1080p | GPU at every size | on par at 0.15 MP, GPU from 1080p | GPU at every size |
| Gradient | CPU to 1080p, on a par at 3840x2160 | CPU to 1080p, GPU at 3840x2160 | CPU at 0.15 MP, GPU from 1080p | GPU at every size |

Where the GPU starts to win between 0.15 and 2.1 MP, the crossover lies in that
range, but no size in between was measured.

The frames of the drone's low-latency mode are 1920x1080: a 3x3 convolution and
the gradient stay on the CPU there when the frame has to be copied, and every
other task is faster on either GPU. The frequency-domain operators are faster on
both GPUs at every size, with the transfer.

### The line chains beside LsdCC

The line chains of [`lib_gpu`](../../libs/gpu/README.md#the-line-chain-detector)
split and fit as `LsdCC` does but link the edge pixels by local rules, which a GPU
can apply to all pixels at once. `compare_line_chains` measures what that does to
the segments, on the 102 images of York Urban with 12 122 segments drawn by hand:

```bash
./tools/scripts/setup_york_urban.sh
bazel run -c opt //evaluation/performance:compare_line_chains -- \
    --ground-truth $PWD/resources/datasets/ground_truth/york_urban_gt.csv \
    --images $PWD/resources/datasets/YorkUrban/images
```

The annotations of York Urban count pixels from 1, the detectors from 0. The script
moves the end points by one pixel for that: the first row of the file begins with
`P1020171.jpg,494.43,417.62`.

A found segment matches a drawn one when their end points are at most 10 pixels apart on
average, or 5 with `--radius 5`. Each segment matches at most once, the nearest pairs
first. The counts of all images are pooled. "Adaptive" are the parameters of
`DetectorProfile::from_image`, which on these images let both detectors search gaps of 2
or 3 pixels; the default parameters search none. The corner rule is the flag
`CC_CORNER_RULE`. On two images the profile asks for a Sobel kernel of 7 taps, on the
others for 3 or 5. The last column is the share of the segments of `LsdCC`, with its gap
search and without the corner rule, that a detector finds within 2 pixels.

| Parameters | Detector | Precision | Recall | F1 | Recall at 5 pixels | F1 at 5 pixels | Segments per image | As `LsdCC` |
|---|---|---|---|---|---|---|---|---|
| default | `LsdCC` | 0.0457 | 0.6726 | 0.0857 | 0.5228 | 0.0666 | 1748 | 1 |
| default | line chains | 0.0473 | 0.6680 | 0.0883 | 0.5184 | 0.0685 | 1679 | 0.707 |
| default | `LsdCC`, corner rule | 0.0500 | 0.6658 | 0.0930 | 0.5202 | 0.0727 | 1582 | 0.801 |
| default | line chains, corner rule | 0.0498 | 0.6628 | 0.0926 | 0.5201 | 0.0726 | 1583 | 0.667 |
| adaptive | `LsdCC`, no gaps | 0.1572 | 0.3646 | 0.2197 | 0.2904 | 0.1750 | 276 | 0.806 |
| adaptive | line chains, no gaps | 0.1544 | 0.3572 | 0.2156 | 0.2842 | 0.1716 | 275 | 0.616 |
| adaptive | `LsdCC` | 0.1551 | 0.3754 | 0.2196 | 0.2988 | 0.1747 | 288 | 1 |
| adaptive | line chains | 0.1530 | 0.3646 | 0.2155 | 0.2905 | 0.1717 | 283 | 0.672 |
| adaptive | `LsdCC`, corner rule | 0.1589 | 0.3770 | 0.2236 | 0.3033 | 0.1799 | 282 | 0.819 |
| adaptive | line chains, corner rule | 0.1545 | 0.3650 | 0.2171 | 0.2968 | 0.1765 | 281 | 0.652 |

With the default parameters the F1 of the chains is 0.003 higher than `LsdCC`'s, from a
higher precision with 4 percent fewer segments, and their recall is 0.005 lower. With
the adaptive ones their F1 is 0.004 lower and their recall 0.011.

The gap search raises the recall of the chains by 0.007 and leaves their F1 as it is;
`LsdCC` gains 0.011 from its own, which can also go on in the middle of a chain. The
corner rule raises the F1 of both detectors, with the default parameters by 0.004 for
the chains, which lose 0.005 of recall at 10 pixels but none at 5. With the adaptive
ones the chains gain 0.002 of F1 at 10 pixels and 0.005 at 5, where the recall
rises by 0.006 too: the ends lie closer to the drawn ones.

The 462 images of Wireframe, whose annotations have to be moved by half a pixel, played
no part in the choice of these rules, and both help there as well. The gap search raises
the recall with the adaptive parameters from 0.391 to 0.403 and the F1 from 0.2590 to
0.2596; the corner rule raises that F1 to 0.2618, and the one with the default parameters
from 0.0912 to 0.0959.

`LsdCC`'s other two flags were tried with the chains and left out. Thick pixels raise the
recall by keeping short diagonal chains, as a smaller least length does: with
the default parameters they give 0.681 and an F1 of 0.0760, a least length of 9 pixels
instead of 10 gives 0.682 and 0.0756. The complex search lowers the F1 by
0.0005, and by 0.0004 with the adaptive parameters.

The two detectors do not find the same segments: 29 percent of `LsdCC`'s have no
counterpart within 2 pixels with the default parameters, where only the linking differs,
and 33 percent with the adaptive ones.

`--time` measures the time instead, from the image in host memory to the segments
there, on the synthetic frames, and refuses to time a device whose points, chains or
ranges differ from the CPU's:

```bash
bazel run -c opt --//tools/bazel/features:cuda=true \
    //evaluation/performance:compare_line_chains -- --time 50
```

On oxygen (GTX 1060, CUDA 12.6; a Ryzen 5 3600 with 12 logical processors; Linux is in
WSL), with the default parameters, in ms. Each value is the median of 50 calls, on
Linux the middle one of three such runs, on Windows of a single run, whose last
seconds shared the machine with another job. `LsdCC` runs on one thread. The stages
are those of the device, measured in calls of their own that wait for it after each
stage.

| System | Frame | Segments | `LsdCC` | chains, CPU, all threads | chains, CPU, one thread | chains, GPU | edges | link | split | fit | download |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Linux | 1920x1080 | 1678 | 55.5 | 50.1 | 86.1 | 8.5 | 1.8 | 4.7 | 1.8 | 0.2 | 0.2 |
| Linux | 3840x2160 | 5367 | 221.9 | 192.0 | 348.1 | 17.4 | 5.7 | 9.1 | 1.6 | 0.3 | 0.4 |
| Windows | 1920x1080 | 1678 | 52.8 | 39.9 | 80.4 | 7.3 | 1.5 | 3.8 | 1.5 | 0.1 | 0.1 |
| Windows | 3840x2160 | 5367 | 216.1 | 151.0 | 325.0 | 16.4 | 5.5 | 8.6 | 1.6 | 0.3 | 0.4 |

From a 1920x1080 frame the device finds the segments in a seventh of `LsdCC`'s time,
from a 3840x2160 one in a thirteenth, copies included. About half of it goes into the
linking. At each size one of the three runs on Linux was slower on the device, 16.3 and
26.1 ms, for a reason that is not known. On the CPU the chains take 10 to 14 percent
less time than `LsdCC` on Linux and 24 to 30 percent less on Windows, with all
threads; on one thread they take 1.5 to 1.6 times as long. On Windows, 27.2 of the
39.9 ms are the edge stage, which runs on one thread as in `LsdCC`.

A later run on the same machine times the chains with a gap search of 3 pixels and the
corner rule beside the default parameters, both in one run. `LsdCC` took longer in it
than in the table above, so compare the columns of this table with each other only.
Linux is again the middle one of three runs of 50 calls, Windows a single one, in ms:

| System | Frame | CPU, all threads | CPU, gaps and corners | GPU | GPU, gaps and corners |
|---|---|---|---|---|---|
| Linux | 1920x1080 | 56.7 | 71.5 | 9.4 | 9.9 |
| Linux | 3840x2160 | 231.0 | 282.2 | 18.3 | 19.7 |
| Windows | 1920x1080 | 40.1 | 50.8 | 7.4 | 8.1 |
| Windows | 3840x2160 | 162.7 | 202.0 | 17.6 | 18.9 |

The two settings cost about a quarter more on the CPU and 0.5 to 1.4 ms on the GPU,
whose single runs on Linux spread much wider than that, up to 25.6 ms at 3840x2160.
Together they also give more segments, 1845 instead of 1678 at 1920x1080. The device found the
segments of the CPU in every run.

## Related

- [libs/eval](../../libs/eval/) — Evaluation framework, `CVPerformanceTaskBase`
- [libs/edge](../../libs/edge/) — Edge detection algorithms under test
- [libs/imgproc](../../libs/imgproc/) — Gradient operators under test
- [libs/lsd](../../libs/lsd/) — LSD variants under test
- [evaluation/thesis](../thesis/) — Precision and accuracy evaluations
