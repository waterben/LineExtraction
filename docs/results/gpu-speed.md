---
question: How much time does the GPU save over the CPU code as it is today, and do the default thresholds of auto still fit?
answer: On the ZBook's RTX A3000 a release build finds the segments of a 3840x2160 frame in 7.6 ms on the GPU against 186 ms on all CPU threads, and matches 10000 lines per side in 9 ms against 186 ms on one thread. The default thresholds still fit or are on the safe side.
measured: 2027-01-01
machine: ZBook, i7-11850H (8 cores, 16 threads), RTX A3000 Laptop 6 GB, driver 580.196.07, CUDA 13.0.88, --config=release, powersave CPU governor, mains power
data: The inputs of the benchmarks of libs/gpu, five images of BSDS500, synthetic 1920x1080 and 3840x2160 frames and three photos of ETH3D
program: libs/gpu/apps/gpu_calibrate.cpp
---
# GPU Speed and Thresholds

The CPU code became faster when OpenCV got its SIMD code and the release build
fast-math, so the GPU's lead was measured again. All figures here are from a release
build at the same commit, one program at a time on an otherwise idle machine. The
card's memory clock was 5501 MHz in every run. "Before" is the run of 2026-12-28 on the
same laptop, a `-c opt` build against the slower CPU code
([measured results](../../evaluation/performance/README.md#measured-results)).

## Results

### Descriptors, matching and filters

Medians of 5 repetitions in ms, copies included, the CPU on one thread. The lines are
per side.

| Program | Lines | CPU before | CPU now | GPU before | GPU now |
|---|---|---|---|---|---|
| `bench_lbd` | 1000 | 151 | 122 | 1.46 | 1.43 |
| `bench_lbd` | 10000 | 1538 | 1212 | 7.71 | 7.25 |
| `bench_lr_descriptor` | 1000 | 9.14 | 9.12 | 1.36 | 1.40 |
| `bench_lr_descriptor` | 10000 | 87.6 | 88.8 | 3.40 | 4.03 |
| `bench_matcher` | 1000 | 147 | 114 | 0.770 | 0.726 |
| `bench_matcher` | 10000 | 17889 | 13363 | 28.0 | 30.5 |
| `bench_line_filter`, stereo | 10000 | 96.9 | 85.9 | 6.40 | 5.92 |
| `bench_line_filter`, motion | 10000 | 78.0 | 73.6 | 19.9 | 20.3 |

The whole line matchers, with `auto` beside both:

| Matcher | Lines | CPU | GPU | Auto |
|---|---|---|---|---|
| Stereo | 100 | 1.38 | 2.55 | 1.41 |
| Stereo | 300 | 4.78 | 2.61 | 2.66 |
| Stereo | 1000 | 14.6 | 2.84 | 2.81 |
| Stereo | 10000 | 186 | 8.58 | 8.73 |
| Motion | 100 | 1.67 | 2.61 | 1.60 |
| Motion | 300 | 5.17 | 2.76 | 2.76 |
| Motion | 1000 | 16.1 | 3.17 | 3.14 |
| Motion | 10000 | 186 | 17.6 | 17.6 |

### Line chains

`compare_line_chains --time 50`, medians in ms:

| Frame | Which | `LsdCC` | Chains, CPU, all threads | Chains, CPU, one thread | Chains, GPU |
|---|---|---|---|---|---|
| 1920x1080 | before | 56.1 | 48.8 | 84.3 | 2.58 |
| 1920x1080 | now | 55.4 | 47.1 | 81.6 | 2.58 |
| 3840x2160 | before | 231 | 187 | 341 | 7.57 |
| 3840x2160 | now | 221 | 186 | 340 | 7.59 |

### Video streams

`measure_line_stream --mode cuda --fps 30 --frames 600`, milliseconds from `push` to
the result, the range of three runs. No frame was dropped.

| Frame | Descriptors | Median before | Median now | 99th percentile now | Largest now |
|---|---|---|---|---|---|
| 1920x1080 | none | 3.10 - 3.12 | 3.68 - 3.69 | 3.76 - 3.79 | 3.81 - 4.05 |
| 1920x1080 | 9x7 | 4.41 - 4.43 | 5.41 - 5.43 | 5.66 - 6.25 | 6.99 - 10.06 |
| 3840x2160 | none | 9.14 - 11.04 | 10.22 - 10.30 | 10.34 - 10.60 | 10.58 - 10.94 |
| 3840x2160 | 9x7 | 13.11 - 16.15 | 14.99 - 15.07 | 15.35 - 15.51 | 16.17 - 16.26 |

The medians are higher than before, but not because of the code. On the same day as the
figures "now", the code of the earlier run (92488a61, `-c opt`) took 3.83 to 3.87 ms for
plain 1920x1080 frames and 16.0 to 16.1 ms for 3840x2160 frames with descriptors. The
code measured here took 3.75 to 3.78 and 15.3 to 15.5 ms in a `-c opt` build. The
segments per frame are the same, 2571 and 10260. So the machine's state differed
between the two days.

### Convolution, FFT and gradient

`eval_performance`, means of 50 runs in ms. BSDS500 is the mean over five images of
0.15 MP. `CPU MT` runs on all threads, `Cuda` includes the copies, `Cuda NT` does not.

| Task | BSDS500 | 1920x1080 | 3840x2160 |
|---|---|---|---|
| Conv 3x3, CPU MT | 0.03 | 0.19 | 0.71 |
| Conv 3x3, Cuda | 0.14 | 0.51 | 1.67 |
| Conv 31x31, CPU MT | 1.02 | 3.51 | 10.4 |
| Conv 31x31, Cuda | 0.17 | 0.76 | 2.90 |
| FFT, CPU MT | 0.70 | 13.7 | 58.5 |
| FFT, Cuda | 0.55 | 3.33 | 17.7 |
| Gradient, CPU MT | 0.07 | 0.54 | 5.05 |
| Gradient, Cuda | 0.38 | 3.07 | 11.4 |
| Gradient, Cuda NT | 0.04 | 0.26 | 0.99 |

`SwitchedGradient` compares with the single-threaded CPU class: 0.54, 7.01 and 34.3 ms
on the CPU against 0.69, 4.54 and 16.4 ms on the GPU.

### Line detectors and frequency filters

Means of 10 runs in ms. The ETH3D column is the mean over three photos.

| Task | BSDS500 | 1920x1080 | 3840x2160 | ETH3D |
|---|---|---|---|---|
| `LsdEL`, CPU MT | 2.58 | 29.5 | 120 | |
| `LsdEL`, edge source on the GPU | 2.27 | 27.3 | 108 | |
| `LsdCC`, CPU ST | 4.31 | 63.1 | 261 | |
| `LsdChains`, CPU MT | 3.64 | 41.5 | 182 | |
| `LsdChains`, GPU | 0.74 | 2.51 | 7.21 | |
| Quadrature filter, CPU MT | 2.69 | 47.6 | 219 | 838 |
| Quadrature filter, GPU | 0.71 | 6.13 | 22.6 | 193 |
| PCLgf, CPU MT | 10.2 | 167 | 754 | 2725 |
| PCLgf, GPU | 2.78 | 31.8 | 131 | 584 |
| PCSqf, CPU MT | 9.74 | 161 | 750 | 2700 |
| PCSqf, GPU | 2.72 | 27.9 | 152 | 524 |

### The thresholds of auto

The size from which the GPU wins in three runs of `lsfm_gpu_calibrate` with 9
repetitions and one over smaller images, in
[calibration/](../../evaluation/performance/calibration/) as
`zbook-a3000-20270101-*.json`, beside the library's default.
`tools/quality/tests/test_calibration_tables.py` holds the table to both:

| Operation | Unit | The GPU wins from | Default |
|---|---|---|---|
| `edges.*` | pixels | 16384 - 19200 | 76800 |
| `frequency.*` | pixels | 16384 - 19200 | 76800 |
| `gradient.gaussian.7` | pixels | 19200 | 76800 |
| `gradient.sobel.3` | pixels | 76800 - 196608 | 76800 |
| `gradient.sobel.7` | pixels | 65536 - 76800 | 76800 |
| `gradient.scharr.3` | pixels | 76800 - 307200 | 76800 |
| `lsd.chains` | pixels | 65536 - 76800 | 76800 |
| `lbd.9x7` | sampled pixels | 286272, the smallest measured | 76800 |
| `lr.grad_img` | sampled positions | 40516 - 97132 | 76800 |
| `match.l2.72` | descriptor pairs | 2500 | 76800 |
| `match.motion`, `match.stereo` | line pairs | 62500 | 62500 |
| `filter.motion` | line pairs | 2500 | 62500 |
| `filter.stereo` | line pairs | 250000 | 250000 |

### Tests and release builds

All tests under `//libs`, `//python` and `//evaluation` ran with
`LSFM_REQUIRE_CUDA_DEVICE=1` in the default, the safe and the release build. The only
GPU cases skipped are those that need a machine without a device.

### Release builds differ

`--config=release` compiles the C++ code with fast-math and the CUDA kernels without,
so the two round differently. In the tests of `//libs/gpu` this gave:

- A segment of `LsdChains` or `LsdCC`'s chains that one side alone finds: at most 0.6 %
  of the segments, 0.02 % of 75908 on a large image.
- LBD descriptors of detected segments: up to 3 % of the values differ, by about 0.02
  in a video frame and up to 0.1 in short segments. End points of detected segments are
  whole numbers, so a sample often lies right between two pixels. For lines off the
  pixel raster the largest difference was 0.000004.
- Left-right descriptors: up to 0.3 % of the values, by up to 7 % of the value.
- Line matching: the same pairs, with 2 to 5 % of their distances off by up to 18 %.

The safe and the default build compare exactly.

## Reading

- The GPU's lead shrank where the CPU code became faster, for the matcher and the LBD
  descriptor by about a quarter, and stayed where it did not.
- Small inputs stay faster on the CPU, and `auto` takes the faster side. It is close to
  parity for the gradient around 76800 pixels.
- No default makes `auto` take the GPU where the CPU is clearly faster. Several lie
  above the measured crossover, so just below them `auto` stays on the CPU and loses up
  to 7 ms, on phase congruency and descriptor matching. A calibration file avoids that.
- The GTX 1060 was not measured again.

## How to reproduce

```bash
flags="--config=release --//tools/bazel/features:cuda=true"
# For CUDA 13 on an Ampere card:
flags="$flags --@opencv//:cuda_arch=86 --@@rules_cuda+//cuda:archs=sm_86"
bazel test $flags --test_env=LSFM_REQUIRE_CUDA_DEVICE=1 //libs/... //python/... //evaluation/...
bazel run $flags //libs/gpu:bench_lbd -- --benchmark_repetitions=5
bazel run $flags //libs/gpu:lsfm_gpu_calibrate -- --device 0 --repetitions 9 --out /tmp/calibration.json
bazel run $flags //evaluation/performance:compare_line_chains -- --time 50
bazel run $flags //evaluation/performance:measure_line_stream -- --mode cuda --fps 30 --frames 600 --size 1920x1080
bazel run $flags //evaluation/performance:eval_performance -- -lp -co -r 50 -f "GPU Gradient"
```

The other benchmarks of `libs/gpu` and the other task groups of `eval_performance`
(`GPU Conv`, `GPU FFT`, `GPU Lsd`, `GPU Frequency`) run the same way.
