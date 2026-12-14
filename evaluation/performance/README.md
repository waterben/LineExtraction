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
| [lsd.cpp](src/lsd.cpp) | Line Segment Detection variants (CC, CP, EL, EP, Burns, FGIOI) |
| [gpuConv.cpp](src/gpuConv.cpp) | GPU convolution: CPU (one thread and all cores) vs OpenCL vs CUDA |
| [gpuFFT.cpp](src/gpuFFT.cpp) | GPU FFT: CPU (one thread and all cores) vs OpenCL vs CUDA with memory transfer analysis |
| [gpuGradient.cpp](src/gpuGradient.cpp) | GPU gradient: Sobel x and y derivatives, CPU (one thread and all cores) vs CUDA with and without transfers |
| [support/parallel_bands.hpp](support/parallel_bands.hpp) | The multi-threaded CPU baselines (banded filters, a parallel FFT) and the scope that pins OpenCV to one thread, tested by `test_parallel_bands` |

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

The GPU benchmarks (gpuConv, gpuFFT, gpuGradient) run in a build with CUDA, which needs a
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

The CUDA FFT tasks plan the transform once per image
size, with `cv::cuda::createDFT`, and reuse that plan on every timed run, so
their times hold the transform alone and not its planning. The OpenCL tasks
run only where OpenCV has an OpenCL device; the OpenCV this repository builds
has OpenCL off.

## Measured results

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
`--@@rules_cuda+//cuda:archs=sm_61`: the root module does not depend on
rules_cuda, so the flag needs its canonical repository name. It reaches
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

## Related

- [libs/eval](../../libs/eval/) — Evaluation framework, `CVPerformanceTaskBase`
- [libs/edge](../../libs/edge/) — Edge detection algorithms under test
- [libs/imgproc](../../libs/imgproc/) — Gradient operators under test
- [libs/lsd](../../libs/lsd/) — LSD variants under test
- [evaluation/thesis](../thesis/) — Precision and accuracy evaluations
