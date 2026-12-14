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

## Related

- [libs/eval](../../libs/eval/) — Evaluation framework, `CVPerformanceTaskBase`
- [libs/edge](../../libs/edge/) — Edge detection algorithms under test
- [libs/imgproc](../../libs/imgproc/) — Gradient operators under test
- [libs/lsd](../../libs/lsd/) — LSD variants under test
- [evaluation/thesis](../thesis/) — Precision and accuracy evaluations
