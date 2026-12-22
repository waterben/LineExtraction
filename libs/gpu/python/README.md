# le_gpu — Python Bindings for the CPU/CUDA Switch

Python bindings for the `libs/gpu` C++ library using
[pybind11](https://pybind11.readthedocs.io/). The module has no dependency on
another `le_*` module and works in a build without CUDA, where `cuda_available()`
is `False` and every choice is `'cpu'`.

## Quick Start

```python
import le_gpu

# What LSFM_BACKEND, LSFM_MIN_PIXELS and LSFM_CUDA_DEVICE set (ValueError if one is malformed)
policy = le_gpu.BackendPolicy.from_environment()

choice = le_gpu.choose_backend(policy, "gradient.sobel.3", 1920 * 1080)
print(choice.backend, choice.reason)   # 'cpu' or 'cuda', and why

# A policy of your own wins over the environment
forced = le_gpu.BackendPolicy(mode="cuda", device=0)

# What a measurement found on this device (written by a calibration run)
calibration = le_gpu.Calibration.load(le_gpu.default_calibration_path())
print(calibration.min_pixels("gradient.sobel.3"))
```

Process an image with the gradient that follows the policy:

```python
import numpy as np

gradient = le_gpu.SwitchedGradient("sobel", 3, policy)
gradient.process(image)          # a uint8 array
gradient.backend                 # 'cpu' or 'cuda': where this image ran
gx, gy = gradient.gx, gradient.gy                    # int16
magnitude, direction = gradient.magnitude, gradient.direction  # float32, radians

# On a machine with a CUDA device: time both paths and keep the result
calibration = le_gpu.calibrate_gradient(sizes=[(640, 480), (1920, 1080)])
calibration.save("gradient-calibration.json")
```

`calibrate_gradient` times the gradients alone, and a program reads one
calibration file. Saving this result to `default_calibration_path()`, or naming
it with `LSFM_CALIBRATION`, therefore leaves matching without a crossover, and
`min_pixels` decides for it. To have both, run the `lsfm_gpu_calibrate` command,
which measures both into one file.

Match descriptors, one per row, by L2 distance:

```python
# float32, C-contiguous, the same number of columns (random stand-ins here)
queries = np.random.random((500, 72)).astype(np.float32)
candidates = np.random.random((600, 72)).astype(np.float32)

matcher = le_gpu.SwitchedMatcher(k=2, radius=0.0, policy=policy)  # radius 0: no limit
query_idx, candidate_idx, distances = matcher.match(queries, candidates)
matcher.backend, matcher.reason  # 'cpu' or 'cuda' for this call, and why

# Only the rows a mask marks non-zero take part; the indices still count every row
query_mask = np.arange(len(queries)) % 2 == 0
query_idx, candidate_idx, distances = matcher.match(queries, candidates, query_mask)
```

As in the other `le_*` modules, arrays must be writable and C-contiguous; wrap a
slice such as `descriptors[:, :36]` with `np.ascontiguousarray()`.

## API

| Name | Description |
|---|---|
| `BackendPolicy(mode="auto", min_pixels=4_000_000, device=0)` | What the caller asks for; `from_environment()` reads the variables |
| `choose_backend(policy, operation, pixels, on_device=False, *, cuda_usable=None, calibration=None)` | A `BackendChoice` with `.backend` (`'cpu'` or `'cuda'`) and `.reason`; `cuda_usable` and `calibration` replace what the machine offers, for a test or a what-if |
| `SwitchedGradient(kind="sobel", kernel_size=3, policy=BackendPolicy(), range=3.0, scale=100.0)` | `process(image)`, then `gx`, `gy`, `magnitude`, `direction`, `backend`, `reason`, `operation`; each result is a copy that later images do not change |
| `SwitchedMatcher(k=1, radius=0.0, policy=BackendPolicy())` | `match(queries, candidates, query_mask=None, candidate_mask=None)` returns query indices (`int32`), candidate indices (`int32`) and distances (`float32`), by query and then by distance; a query has up to `k` matches (0: every candidate, on the CPU) no farther than `radius` (0: no limit). Then `backend`, `reason`; each result is a copy that later matches do not change; `ValueError` for input the matcher refuses |
| `matcher_operation(descriptor_size)` | The operation name of the policy and the calibration, such as `'match.l2.72'` |
| `calibrate_gradient(sizes=[], repetitions=9, device=0)` | A `Calibration` of the device from timed CPU and GPU runs; `RuntimeError` without a usable CUDA device |
| `cuda_device_count()`, `cuda_device(index)`, `cuda_available(device=0)` | The CUDA devices the process can use |
| `Calibration`, `CalibrationSample`, `CudaDevice`, `find_crossover` | Timed runs per operation and the crossover found in them, with `save`, `load`, `to_json`, `from_json` |
| `default_calibration_path()` | The file `LSFM_CALIBRATION` or the per-user place names |
| `DEFAULT_MIN_PIXELS`, `NEVER_PIXELS` | The default threshold, and the crossover of an operation the GPU never wins |

See [libs/gpu/README.md](../README.md) for the rule `choose_backend` applies.
