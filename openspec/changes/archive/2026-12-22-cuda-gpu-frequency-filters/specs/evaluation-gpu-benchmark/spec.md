## MODIFIED Requirements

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
