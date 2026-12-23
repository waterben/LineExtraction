# le_gpu — Python Bindings for the CPU/CUDA Switch

Python bindings for the `libs/gpu` C++ library using
[pybind11](https://pybind11.readthedocs.io/). The module imports `le_geometry`,
whose line segments the line descriptors, filters and matchers take, `le_edge`, whose
`EdgeSourceI` the switched edge sources are, and `le_lsd`, whose detector interface the
line detector has, and works in a build without CUDA,
where `cuda_available()` is `False` and every choice is `'cpu'`.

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

# The frequency-domain operators follow the policy the same way
quadrature = le_gpu.SwitchedQuadratureLgf(wavelength=5.0, policy=policy)
quadrature.process(image)
even, odd_x, odd_y = quadrature.even, quadrature.odd_x, quadrature.odd_y  # float32

congruency = le_gpu.SwitchedPhaseCongruency("pc_lgf", scales=4, policy=policy)
congruency.process(image)
congruency.phase_congruency      # float32, 0 to 1

# On a machine with a CUDA device: time both paths and keep the result
sizes = [(640, 480), (1920, 1080)]
calibration = le_gpu.calibrate_gradient(sizes=sizes)
le_gpu.calibrate_edges(calibration, sizes=sizes)      # adds the edge sources
le_gpu.calibrate_frequency(calibration, sizes=sizes)  # adds the frequency operators
calibration.save("image-calibration.json")
```

`save` replaces the whole file, and a program reads one calibration file: the
one `LSFM_CALIBRATION` names, or `default_calibration_path()`. An operation the
file does not hold is decided by `min_pixels`, whose default stands for the
operation's own default threshold. A calibration from
`calibrate_gradient` alone holds no edge source and no frequency operator, and no
function here times matching, the line descriptors, the line filters, the line
matchers or the line detector, so a file saved from Python leaves them out. The `lsfm_gpu_calibrate` command
measures all of them into one file.

Find edges and trace them into segments:

```python
import le_edge

edges = le_gpu.SwitchedEdgeSourceSobel(low=0.004, high=0.012, policy=policy)
edges.process(image)
edges.backend, edges.reason          # where this image ran, and why
edges.direction_map(), edges.seeds()  # an int8 array, a list of linear indices

linking = le_edge.EsdLinking_i32()   # _i32: the magnitude is the squared one, int32
linking.detect(edges)
segments, points = linking.segments(), linking.points()
```

The line detectors of `le_lsd` have an edge source of their own on the CPU. In C++ a
detector takes the switched one as a type
([the switched edge source](../README.md#the-switched-edge-source)).

Detect line segments:

```python
detector = le_gpu.LsdChains(max_gap=3, flags=le_lsd.CC_CORNER_RULE, policy=policy)
detector.detect(image)                  # a uint8 array
segments = detector.line_segments()     # a list of le_geometry.LineSegment
detector.backend, detector.reason       # 'cpu' or 'cuda' for this image, and why
```

`max_gap` joins chains over so many missing pixels, and the corner rule cuts them where
they turn sharply; both are off by default.
It takes the place of any other `le_lsd.LsdBase`. Its segments are close to those
of `le_lsd.LsdCC` with the same arguments, not the same ones
([why](../README.md#the-line-chain-detector)).

Detect the line segments of a video in the background:

```python
stream = le_gpu.LineStream(policy=policy)   # the arguments of LsdChains, kernel_size and depth=2
for frame in frames:                        # uint8 arrays, copied by push
    if not stream.push(frame):              # full: take a result first, or drop the frame
        use(stream.pop().segments)          # waits for the oldest frame
        stream.push(frame)
while (lines := stream.pop()) is not None:  # None once no frame is pending
    use(lines.segments)
```

Each result also has the `frame` number, the `backend`, the `reason` and the
`milliseconds` from the call of `push` to the result
([more](../README.md#line-segments-of-a-video), and
[the gpu-line-stream spec](../../../openspec/specs/gpu-line-stream/spec.md)).

With `descriptors=(9, 7)` a result also has the LBD descriptors of its segments, 9 bands
of 7 rows, as `SwitchedLbd` below gives them for the Sobel derivatives of the frame:

```python
stream = le_gpu.LineStream(policy=policy, descriptors=(9, 7))
stream.push(frame)
lines = stream.pop()
lines.descriptors         # float32, one row of 72 values per segment; None without the argument
lines.descriptor_backend  # 'cpu' or 'cuda': where they were computed
```

Describe line segments from their gradient, one row per line:

```python
import le_geometry

lines = [le_geometry.LineSegment.from_endpoints(10.0, 20.0, 90.0, 35.0)]  # x1, y1, x2, y2
lbd = le_gpu.SwitchedLbd(policy=policy)     # 9 bands of 7 rows
descriptors = lbd.describe(gx, gy, lines)   # float32, 72 values per line
lbd.backend, lbd.reason                     # 'cpu' or 'cuda' for this call, and why

# The left-right descriptor of the stereo and motion matchers also reads the image
lr = le_gpu.SwitchedLrDescriptor(policy=policy)
descriptors = lr.describe(gx, gy, image, lines)  # float32, 40 values per line
```

Choose the pairs of lines worth comparing, in stereo images or between two frames:

```python
moved = [le_geometry.LineSegment.from_endpoints(4.0, 20.0, 84.0, 35.0)]

stereo = le_gpu.SwitchedStereoLineFilter(height=480, max_disparity=64.0, policy=policy)
pairs = stereo.candidates(lines, moved)  # int32 rows (left index, right index): [[0, 0]]

motion = le_gpu.SwitchedMotionLineFilter(width=640, height=480, policy=policy)
pairs = motion.candidates(lines, moved, movement=(6.0, 0.0))  # rows (new index, previous index)
```

Match the lines of two images in one call, from the pairs to the check of both
directions:

```python
stereo = le_gpu.SwitchedStereoLineMatcher(height=480, max_disparity=64.0, policy=policy)
left_images = right_images = (gx, gy, image)     # int16, int16 and uint8, or all float32
pairs, distances = stereo.match(left_images, lines, right_images, moved)

motion = le_gpu.SwitchedMotionLineMatcher(width=640, height=480, policy=policy)
previous = lr.describe(gx, gy, image, moved)     # descriptors can stand in for the images
pairs, distances = motion.match_descriptors(descriptors, lines, previous, moved, movement=(6.0, 0.0))
```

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
| `BackendPolicy(mode="auto", min_pixels=76_800, device=0)` | What the caller asks for; `from_environment()` reads the variables |
| `choose_backend(policy, operation, pixels, on_device=False, *, cuda_usable=None, calibration=None)` | A `BackendChoice` with `.backend` (`'cpu'` or `'cuda'`) and `.reason`; `cuda_usable` and `calibration` replace what the machine offers, for a test or a what-if |
| `SwitchedGradient(kind="sobel", kernel_size=3, policy=BackendPolicy(), range=3.0, scale=100.0)` | `process(image)`, then `gx`, `gy`, `magnitude`, `direction`, `backend`, `reason`, `operation`; each result is a copy that later images do not change |
| `SwitchedEdgeSourceSobel(low=0.004, high=0.012, policy=BackendPolicy())`, `SwitchedEdgeSourceScharr(...)`, `SwitchedEdgeSourceLaplace(...)` | Edge sources of a gradient, or of the zero crossings of a Laplacian beside a Sobel gradient. Each is a `le_edge.EdgeSourceI` with its methods (`process`, `gx`, `gy`, `magnitude`, `direction`, `direction_map`, `seeds`, `hysteresis`, `hysteresis_binary`, `results`, ...) and options (`values()`, `set_int`, ...); then `policy`, `backend`, `choice`, `reason`, `operation`. The magnitude is the squared one, `int32` |
| `SwitchedQuadratureLgf(wavelength=5.0, sigma_on_f=0.55, policy=BackendPolicy())` | The Log-Gabor quadrature filter: `process(image)`, then `even`, `odd_x`, `odd_y`, `odd` (the magnitude), `direction`, `energy`, `phase`, `backend`, `choice`, `reason`, `operation`, `parameters` (a dict by keyword) |
| `SwitchedPhaseCongruency(kind="pc_lgf", scales=4, policy=BackendPolicy(), ...)` | Phase congruency with the bank of `PCLgf` (`'pc_lgf'`) or `PCSqf` (`'pc_sqf'`): what the quadrature filter reads back, and `phase_congruency`. Keyword only: `min_wavelength`, `wavelength_factor`, `sigma_on_f` (`pc_lgf`), `scale`, `scale_factor`, `kernel_spacing` (`pc_sqf`), `k`, `cut_off`, `gain`, `deviation_gain`, `noise_method` (-1, the median, -2, the Rayleigh mode, or a fixed threshold); `ValueError` for a value out of range |
| `SwitchedLbd(bands=9, band_width=7, policy=BackendPolicy())` | `describe(dx, dy, lines)` returns the LBD descriptors of a list of `le_geometry.LineSegment` as a `float32` array with one row of `8 * bands` values per line, from two gradient arrays, both `int16` or both `float32`: what `le_lfd.FdcLBD` gives for the same gradients as `float32`, the only type it reads. Then `backend`, `reason`, `operation`; each result is an array of its own; `ValueError` for input the descriptor refuses |
| `SwitchedLrDescriptor(pos=-1.0, step_dir=1.0, lstep=1.0, policy=BackendPolicy())` | `describe(gx, gy, img, lines)` returns the left-right descriptors of a list of `le_geometry.LineSegment` as a `float32` array with one row of 40 values per line, from `int16` gradients with a `uint8` image or from three `float32` arrays: what `le_lfd.FdcGenericLR` gives for the same arrays as `float32`, the only type it reads. Then `backend`, `reason`, `operation`; each result is an array of its own; `ValueError` for input the descriptor refuses |
| `SwitchedStereoLineFilter(height, max_disparity=10000.0, angle_th=45.0, min_y_overlap=0.5, policy=BackendPolicy())` | `candidates(left, right)` returns the pairs of two lists of `le_geometry.LineSegment` that can show the same line, as an `int32` array of rows (left index, right index), sorted: the pairs of `StereoLineFilter::create` in `lib_lfd`. Then `backend`, `reason`, `operation`; each result is a copy; `ValueError` for input the filter refuses |
| `SwitchedMotionLineFilter(width, height, angle_th=5.0, max_distance=200.0, policy=BackendPolicy())` | `candidates(current, previous, movement=(0.0, 0.0))` does the same for the lines of two frames, with the pairs of `MotionLineFilter::create`; `movement` is that of the image from the previous frame to the new one in pixels, and `max_distance` the largest distance after it, 0 for no limit |
| `SwitchedStereoLineMatcher(height, max_disparity=10000.0, angle_th=5.0, min_y_overlap=0.5, max_distance=0.0, pos=-1.0, step_dir=1.0, lstep=1.0, policy=BackendPolicy())` | `match(left_images, left, right_images, right)` returns the matches of two lists of `le_geometry.LineSegment` as an `int32` array of rows (left index, right index), sorted, and a `float32` array of their distances: those of `StereoLineMatcher` in `lib_lfd`. The images of a side are the tuple `(gx, gy, img)` `SwitchedLrDescriptor.describe` takes; `match_descriptors(left_descriptors, left, right_descriptors, right)` takes its results instead. `max_distance` is the largest distance of two descriptors, 0 for no limit. Then `backend`, `reason`, `operation`; `ValueError` for input the filter or the descriptor refuses |
| `SwitchedMotionLineMatcher(width, height, angle_th=5.0, max_distance=1000.0, pos=-1.0, step_dir=1.0, lstep=1.0, policy=BackendPolicy())` | The same for the lines of two frames, with the matches of `MotionLineMatcher`: `match(current_images, current, previous_images, previous, movement=(0.0, 0.0))` and `match_descriptors`. `max_distance` is that of `SwitchedMotionLineFilter`, in pixels |
| `LineStream(th_low=0.004, th_high=0.012, min_pix=10, max_gap=0, err_dist=2.0, flags=0, kernel_size=3, depth=2, policy=BackendPolicy(), descriptors=None)` | `push(image)` copies a two-dimensional `uint8` array and returns, `False` when `depth` frames are pending; `pop()` waits for the oldest frame and gives a `StreamedLines` (`frame`, `segments`, `backend`, `reason`, `milliseconds`, `descriptors`, `descriptor_backend`), or `None` when none is pending; `ready()`, `pending`; `ValueError` for an argument out of range or another array |
| `LsdChains(th_low=0.004, th_high=0.012, min_pix=10, max_gap=0, err_dist=2.0, flags=0, policy=BackendPolicy())` | A `le_lsd.LsdBase`: `detect(image)` in a two-dimensional `uint8` array, then `line_segments()`, `lines()`, `end_points()`, `backend`, `reason`, `operation`; `image_data()` is empty; `set_value` takes the arguments under the names of `le_lsd.LsdCC`, and `'grad_kernel_size'` (3 or 5); `flags` is 0 or `le_lsd.CC_CORNER_RULE`; each result is a copy that later images do not change; `ValueError` for a setting out of range or another array |
| `SwitchedMatcher(k=1, radius=0.0, policy=BackendPolicy())` | `match(queries, candidates, query_mask=None, candidate_mask=None)` returns query indices (`int32`), candidate indices (`int32`) and distances (`float32`), by query and then by distance; a query has up to `k` matches (0: every candidate, on the CPU) no farther than `radius` (0: no limit). Then `backend`, `reason`; each result is a copy that later matches do not change; `ValueError` for input the matcher refuses |
| `matcher_operation(descriptor_size)` | The operation name of the policy and the calibration, such as `'match.l2.72'` |
| `calibrate_gradient(sizes=[], repetitions=9, device=0)` | A `Calibration` of the device from timed CPU and GPU runs of the gradients; `RuntimeError` without a usable CUDA device |
| `calibrate_edges(calibration, sizes=[], repetitions=9, device=0)` | Times the three edge sources with their default options and adds them to a `Calibration` of the device; errors as for `calibrate_frequency` |
| `calibrate_frequency(calibration, sizes=[], repetitions=9, device=0)` | Times the three frequency operators with their default parameters and adds them to a `Calibration` of the device; `RuntimeError` without a usable CUDA device, `ValueError` for another device's calibration |
| `cuda_device_count()`, `cuda_device(index)`, `cuda_available(device=0)` | The CUDA devices the process can use |
| `Calibration`, `CalibrationSample`, `CudaDevice`, `find_crossover` | Timed runs per operation and the crossover found in them, with `save`, `load`, `to_json`, `from_json` |
| `default_calibration_path()` | The file `LSFM_CALIBRATION` or the per-user place names |
| `DEFAULT_MIN_PIXELS`, `NEVER_PIXELS` | The default threshold of an operation without one of its own, and the crossover of an operation the GPU never wins |

Every array an operator returns is `float32` (the `gx` and `gy` of a gradient or an
edge source are `int16`, its magnitude is `int32` and its maps `int8` or `uint8`) and
a copy that later images do not change. `process` takes a
two-dimensional `uint8` array.

See [libs/gpu/README.md](../README.md) for the rule `choose_backend` applies.
