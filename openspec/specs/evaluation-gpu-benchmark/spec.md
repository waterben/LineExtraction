# evaluation-gpu-benchmark Specification

## Purpose
Defines what the GPU benchmark of `eval_performance` measures: the GPU tasks,
the CPU baseline they are compared with, the frame sizes they run on and how
the measured results are recorded, so a later GPU port can state its gain
against a fair, repeatable reference.

## Requirements

### Requirement: The CUDA FFT reuses its plan

The CUDA FFT tasks SHALL plan the transform once per image size and reuse that
plan on every timed run, and their result MUST match the CPU's FFT of the
same image.

#### Scenario: A reused plan gives the CPU's spectrum

- **WHEN** the CUDA FFT runs twice on the same 32-bit float image with the plan
  kept from the first run
- **THEN** both spectra match the CPU's `cv::dft` of that image within a
  relative error of 1e-4

### Requirement: The GPU gradient is benchmarked against the CPU's

The benchmark SHALL time a Sobel gradient computed with CUDA, once including
the transfer of the image to the GPU and of the result back and once without
either, beside the same gradient on the CPU, and the CUDA result MUST match
the CPU's.

#### Scenario: The CUDA Sobel gradient matches the CPU

- **WHEN** the CUDA Sobel x and y derivatives of an 8-bit image are compared
  with OpenCV's CPU Sobel of the same image, kernel size and border
- **THEN** every pixel differs by at most 1e-3

### Requirement: Every CPU task in the GPU comparison has a single-threaded and a multi-threaded variant

Each CPU task the GPU benchmark compares with a CUDA task (the Gaussian blur,
the FFT, the Sobel gradient, the Log-Gabor quadrature filter and phase
congruency) SHALL run once on a single thread and once
across all CPU cores, and the multi-threaded result MUST equal the
single-threaded one: bit for bit for the blur and the gradient, within a
relative error of 1e-4 for the FFT, and for the frequency-domain operators
within 1e-3 of the largest value for the even and odd responses and within 5e-3
for the odd magnitude and the phase congruency.

#### Scenario: The banded blur equals the whole-image blur

- **WHEN** a 3840x2160 8-bit frame is blurred with a 15x15 Gaussian kernel
  once over the whole image and once in horizontal bands processed in
  parallel
- **THEN** the two results are identical in every pixel

#### Scenario: The banded gradient equals the whole-image gradient

- **WHEN** the Sobel x and y derivatives of a 3840x2160 8-bit frame are
  computed once over the whole image and once in parallel bands
- **THEN** the two results are identical in every pixel

#### Scenario: The parallel FFT equals the single-threaded FFT

- **WHEN** the FFT of a 1920x1080 32-bit float frame is computed once with
  `cv::dft` on one thread and once with its row and column passes spread
  over threads
- **THEN** the two spectra agree within a relative error of 1e-4

#### Scenario: The single-threaded variant runs on one thread

- **WHEN** a single-threaded CPU task runs
- **THEN** OpenCV's thread count is 1 for the duration of the run and is
  restored afterwards

#### Scenario: The parallel frequency operators equal the CPU classes

- **WHEN** an image is filtered by `QuadratureLGF`, `PCLgf` or `PCSqf` and by
  the multi-threaded version of the same operator
- **THEN** the responses agree within 1e-3, and the odd magnitude or the phase
  congruency within 5e-3, of the largest value

### Requirement: The benchmark runs on the drone's frame sizes

The benchmark's data providers SHALL include a synthetic 1920x1080 frame and
a synthetic 3840x2160 frame, generated at run time from a fixed seed, and an
`ETH3D` provider over the images `tools/scripts/setup_eth3d.sh` downloads,
which yields nothing when they are absent.

#### Scenario: Synthetic frames have the requested size and are reproducible

- **WHEN** the synthetic provider is asked for its 1920x1080 frame twice
- **THEN** it returns two identical 8-bit frames of 1920x1080 pixels whose
  content is not constant

#### Scenario: A missing ETH3D download leaves the provider empty

- **WHEN** the ETH3D provider is created and no ETH3D image has been
  downloaded
- **THEN** it provides no image and the benchmark runs the other providers

### Requirement: Measured results are recorded with their setup

`evaluation/performance/README.md` SHALL record, for each machine the GPU
benchmark was run on, the mean time and its standard deviation of each GPU
comparison task per data set over 50 runs, or over at least 10 runs and with
their number for the frequency-domain operators, whose single run takes seconds,
as the benchmark reports them, the CPU and GPU model, the NVIDIA driver and CUDA versions,
the CPU thread count, and per task the smallest measured frame size at which
the CUDA task including transfers is faster than the multi-threaded CPU task,
or that none is.

#### Scenario: A results table names its setup and crossover

- **WHEN** a reader opens the GPU results of a machine in
  `evaluation/performance/README.md`
- **THEN** the table names the machine's CPU, GPU, driver, CUDA version and
  thread count, gives the mean per task and data set, and states the
  crossover size per task
