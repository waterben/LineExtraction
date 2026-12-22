## MODIFIED Requirements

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
