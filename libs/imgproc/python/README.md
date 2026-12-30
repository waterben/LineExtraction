# le_imgproc - Python Bindings for Image Processing Library

Python bindings for the `libs/imgproc` C++ library using [pybind11](https://pybind11.readthedocs.io/).

## Overview

This module exposes the image filter interface hierarchy to Python:

- **Core types**: `Range`, `Value`, `ValueManager`, `FilterData`
- **Abstract interfaces**: `FilterI`, `GradientI`, `LaplaceI`
- **Gradient filters**: `SobelGradient`, `ColorSobelGradient`, `ScharrGradient`, `PrewittGradient`
- **Laplacian filters**: `LaplaceSimple`, `LoG`, `LaplaceCV`
- **Extra gradients**: `RCMGradientColor` and `RCMGradient` (robust color morphological gradient), and `SusanGradient` in the separate module `le_imgproc_contrib`, because it wraps third-party code that is not MIT licensed
- **Image operators**: `NoOp`, `GaussianBlurOperator`, `MedianBlurOperator`, `BlurOperator`, `BilateralOperator`, `FastNlMeansOperator`, `GaussianNoiseOperator`, `UniformNoiseOperator`, `ResizeOperator`, `RotateOperator`, `ScaleOperator`, `TranslateOperator`, `PipelineOperator`
- **Quadrature filters**: `QuadratureG2`, `QuadratureLGF`, `QuadratureS`, `QuadratureSF`
- **Display mapping**: `to_display`, any single-channel array to 8 bit, and
  `direction_to_display`, the gradient direction to 8 bit
- **Gradient arrows**: `gradient_arrows` and `angle_arrows`, one arrow per block of pixels

Images are passed as NumPy arrays and automatically converted to/from `cv::Mat` via [cvnp](https://github.com/pthom/cvnp) — a Pybind11 type-caster that uses shared memory (zero-copy) for the conversion.

## NumPy Array Requirements

All `le_*` functions that accept images require the input NumPy array to meet two conditions:

- **Writable**: The array must not be read-only. `np.asarray(x)` may return a read-only view; use `np.array(x)` to get a writable copy.
- **C-contiguous**: The array must have a contiguous row-major memory layout. NumPy slices (e.g. `img[10:50, 20:80]`) are typically non-contiguous; wrap them with `np.ascontiguousarray()` before passing.

Arrays from `cv2.imread()` or created directly with `np.zeros()` / `np.ones()` always satisfy both conditions.

## Interoperability with `cv2`

The `le_*` modules and the official OpenCV Python package (`cv2`) can be used together without any conflict. Their OpenCV builds are fully isolated at the binary level: `le_*` extension modules statically embed OpenCV (no external `libopencv_*.so`), while the `cv2` pip wheel bundles its own private OpenCV copy. Neither links a shared system OpenCV library, so symbol conflicts are impossible.

Interoperability works through NumPy as the common data format — cvnp uses only the NumPy buffer protocol (shape, dtype, strides) and is entirely independent of `cv2`'s internal types. In practice:

```python
import cv2
import le_lsd, le_geometry

# cv2.imread returns a writable, C-contiguous NumPy array — passes directly to le_*
img = cv2.imread("image.png", cv2.IMREAD_GRAYSCALE)
det = le_lsd.LsdCC()
det.detect(img)  # no conversion or copying needed

canvas = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
le_geometry.draw_lines_random_inplace(canvas, det.line_segments())
cv2.imwrite("result.png", canvas)
```

**Note:** `cv2` (`opencv-python`) is a dependency of the uv development environment only, not of the Bazel Python toolchain. In Bazel Python environments it is not available; use PIL/Pillow or pure NumPy for image loading instead, and call `np.array()` rather than `np.asarray()` to ensure writability.

## Quick Start

```python
import numpy as np
import le_imgproc

# Create a test image with a vertical edge
img = np.zeros((100, 100), dtype=np.uint8)
img[:, 50:] = 255

# Compute Sobel gradient
grad = le_imgproc.SobelGradient()
grad.process(img)

# Access results
magnitude = grad.magnitude()  # numpy array (float32)
direction = grad.direction()  # numpy array (float32)
gx = grad.gx()  # X-gradient (int16)
gy = grad.gy()  # Y-gradient (int16)

# All results as dict
results = grad.results()  # {"gx": FilterData, "gy": ..., "mag": ..., "dir": ...}
```

## Available Filters

### Gradient Operators

| Class | Description | Parameters |
|-------|-------------|------------|
| `SobelGradient` | Sobel derivative gradient (3x3, 5x5, 7x7) | `grad_kernel_size` |
| `ColorSobelGradient` | Sobel gradient of all channels of a color image combined | `grad_kernel_size` |
| `ScharrGradient` | Scharr derivative gradient (3x3, more accurate) | — |
| `PrewittGradient` | Prewitt derivative gradient (3x3) | — |
| `le_imgproc_contrib.SusanGradient` | SUSAN edge/corner gradient | `grad_brightness_th`, `grad_small_kernel`, `grad_max_no` |
| `RCMGradientColor` | Robust Color Morphological Gradient (3-channel) | `grad_mask_size`, `grad_rejection`, `grad_color_norm` |
| `RCMGradient` | Robust Morphological Gradient (1-channel) | `grad_mask_size`, `grad_rejection`, `grad_norm_type` |

`ColorSobelGradient` finds an edge between two colors of the same brightness,
which the gray image does not show. It binds `lsfm::ColorSobelDerivative`, see
[Color Gradient](../README.md#color-gradient):

```python
color = np.full((100, 100, 3), 100, np.uint8)
color[:, 50:] = (100, 60, 178)  # BGR, about the gray value of the left half

grad = le_imgproc.ColorSobelGradient()
grad.process(color)  # (rows, cols, channels) in, one-channel gradient out
magnitude = grad.magnitude()
```

### Laplacian Operators

| Class | Description | Parameters |
|-------|-------------|------------|
| `LaplaceSimple` | Simple 3×3 Laplacian convolution | — |
| `LoG` | Laplacian of Gaussian | `grad_kernel_size`, `grad_kernel_spacing`, `grad_kernel_scale` |
| `LaplaceCV` | OpenCV `cv::Laplacian` wrapper | `grad_kernel_size` |

### Quadrature Filters

| Class | Description | Parameters |
|-------|-------------|------------|
| `QuadratureG2` | Steerable G2/H2 separable filter pair | `grad_kernel_size`, `grad_kernel_spacing` |
| `QuadratureLGF` | Log-Gabor filter (frequency domain) | `grad_waveLength`, `grad_sigmaOnf` |
| `QuadratureS` | Difference of Poisson (spatial domain) | `grad_kernel_size`, `grad_kernel_spacing`, `grad_kernel_scale`, `grad_scale`, `grad_muls` |
| `QuadratureSF` | Difference of Poisson (frequency domain) | `grad_kernel_spacing`, `grad_scale`, `grad_muls` |

### Image Operators

An operator takes its parameters when it is constructed.

| Class | Description | Arguments |
|-------|-------------|-----------|
| `ImageOperator` | Abstract base class for operators | — |
| `NoOp` | Identity (pass-through) operator | — |
| `GaussianBlurOperator` | Gaussian blur | `sigma`, `ksize_w`, `ksize_h`, or `kernel_size` alone |
| `MedianBlurOperator` | Median blur | `ksize` |
| `BlurOperator` | Simple box blur | `kernel_size` |
| `BilateralOperator` | Bilateral edge-preserving filter | `d`, `sigma_color`, `sigma_space` |
| `FastNlMeansOperator` | Non-local means denoising | `h`, `template_window_size`, `search_window_size` |
| `GaussianNoiseOperator` | Add Gaussian noise | `sigma`, `mean` |
| `UniformNoiseOperator` | Add uniform random noise | `lower`, `upper` |
| `ResizeOperator` | Resize image | `width`, `height`, `interpolation` |
| `RotateOperator` | Rotate image around pivot | `angle`, `pivot_x`, `pivot_y`, `interpolation` |
| `ScaleOperator` | Scale image around pivot | `scale`, `pivot_x`, `pivot_y`, `interpolation` |
| `TranslateOperator` | Translate (shift) image | `dx`, `dy`, `interpolation` |
| `PipelineOperator` | Chain multiple operators sequentially | — |

## Display Mapping

`to_display(array)` maps a data layer, such as a gradient or a segment map, to
8 bit so that it can be shown as a gray image:

```python
image, lowest, highest = le_imgproc.to_display(grad.magnitude())
```

`image` is a new `uint8` array of the same size, in which 0 stands for `lowest`
and 255 for `highest`, linearly in between. The array has one channel of
`uint8`, `int8`, `uint16`, `int16`, `int32`, `float32` or `float64`; another
type or shape, or an empty array, raises a `ValueError`.

- A constant array becomes all 0, and `lowest` equals `highest`.
- NaN and infinity do not count for the range. NaN and `-inf` become 0, `+inf`
  becomes 255. An array without a finite value has the range `(0, 0)`.

## Direction for Display

`direction_to_display(gx, gy)` gives what `to_display` gives of the direction
`atan2(gy, gx)` in radians, pixel for pixel and with the same range, without
computing that `float64` array first
([how](../../../docs/concepts/direction-display.md)):

```python
image, lowest, highest = le_imgproc.direction_to_display(grad.gx(), grad.gy())
```

`gx` and `gy` are `int16` arrays of one size with one channel, as the Sobel,
Scharr and Prewitt gradients of 8 bit images give them; another type or size, or
an empty array, raises a `ValueError`. It releases the interpreter lock and uses
OpenCV's threads.

## Gradient Arrows

`gradient_arrows(gx, gy, magnitude, cell, threshold, scaled)` gives one arrow
per block of `cell` x `cell` pixels, along the block's mean gradient:

```python
grad = le_imgproc.SobelGradient()
grad.process(img)
arrows = le_imgproc.gradient_arrows(
    grad.gx(), grad.gy(), grad.magnitude(), cell=8, threshold=10, scaled=True
)  # float32 (n, 4): x1, y1, x2, y2
```

Pixel (x, y) is centered at (x, y). A block cut by the right or lower border
averages the pixels it has. It is kept if its mean magnitude is above the
threshold and its mean gradient is not zero. The arrow runs from center - v to
center + v, pointing from dark to bright; v is the mean gradient over the largest
mean-gradient length of all blocks, or over its own length with `scaled=False`,
times `cell / 2`. The three arrays have one size and one channel of `int16`,
`int32`, `float32` or `float64`; another type or size, or a cell below 1, raises
a `ValueError`.

`angle_arrows(angle, weight, cell, threshold, scaled)` does the same for an
angle of each pixel, such as the phase of a quadrature filter:

```python
quad = le_imgproc.QuadratureG2()
quad.process(img)
arrows = le_imgproc.angle_arrows(
    quad.phase(), quad.energy(), cell=8, threshold=10, scaled=True
)
```

A block's angle is that of the sum of its pixels' unit vectors, each weighted by
its weight, so angles on both sides of a full turn do not cancel. The mean weight
takes the place of the magnitude for the threshold and of the gradient's length
for the arrow's. An angle of 0 points right, pi / 2 down. `angle` is `float32` or
`float64`, `weight` at least 0.

`gradient_arrows`, `angle_arrows` and `process` of the Sobel, color Sobel, Scharr
and Prewitt gradients release the Python interpreter lock while they work, so other
threads keep running. Do not change the arrays or use the same gradient object from
another thread meanwhile.

## Type Presets

Most filter classes are available in multiple type presets via name suffixes:

| Suffix | Input Type | Float Type | Example |
|--------|-----------|------------|---------|
| *(none)* | `uint8` | `float32` | `QuadratureG2()` |
| `_f32` | `float32` | `float32` | `QuadratureG2_f32(int_lower=0.0, int_upper=1.0)` |
| `_f64` | `float64` | `float64` | `QuadratureG2_f64(int_lower=0.0, int_upper=1.0)` |

Image operators additionally have a `_16u` preset for 16-bit unsigned input.

## Quadrature Filter Usage

```python
import le_imgproc
import numpy as np

img = np.zeros((64, 64), dtype=np.uint8)
img[:, 32:] = 255

# G2: steerable Gaussian
g2 = le_imgproc.QuadratureG2(kernel_size=9)
g2.process(img)
even = g2.even()  # Symmetric (line) response
odd = g2.odd()  # Antisymmetric (edge) magnitude
ox, oy = g2.odd_xy()  # X/Y odd components
energy = g2.energy()  # Local energy
phase = g2.phase()  # Local phase
direction = g2.direction()
laplace = g2.laplace()  # Alias for even()

# Steering (G2 only)
g2_steered, h2_steered = g2.steer(direction)
g2_xy, h2_xy = g2.steer_xy(ox, oy)

# Log-Gabor (frequency domain)
lgf = le_imgproc.QuadratureLGF(wave_length=5.0, sigma_onf=0.55)
lgf.process(img)

# Thresholds and ranges
et = lgf.even_threshold(0.5)  # Threshold at 50% of range
er = lgf.energy_range()  # Range object with .lower, .upper
```

## Parameter Configuration

Filters inherit from `ValueManager` for runtime parameter tuning:

```python
grad = le_imgproc.SobelGradient()

# List all parameters
params = grad.values()  # dict {name: Value}
texts = grad.descriptions()  # dict {name: str}, with the same keys

# Get/set specific parameter
grad.set_int("grad_kernel_size", 5)
val = grad.get_value("grad_kernel_size")
print(val.get_int())  # 5

# Read a value without knowing its type beforehand
print(val.type_name)  # int
print(val.value)  # 5, a plain Python int
```

A `Value` has two read-only properties. `type_name` is `"float"`, `"int"`,
`"bool"`, `"str"`, or `"none"` for an unset value. `value` is the content as a
plain Python `float`, `int`, `bool` or `str`, and `None` for an unset value. The
typed getters such as `get_int()` raise if the value holds another type.

Reading a name that is not registered raises a `KeyError`. Setting one is ignored.

## Build & Test

```bash
# Build the Python module
bazel build //libs/imgproc/python:le_imgproc

# Run C++ binding tests
bazel test //libs/imgproc/python:test_filter_binding

# Run Python tests
bazel test //libs/imgproc/python:test_le_imgproc

# Run all tests
bazel test //libs/imgproc/python/...
```

## Architecture

```
python/
├── src/
│   ├── filter_binding.hpp           # Binding function declarations
│   ├── filter_binding.cpp           # Core types + gradient bindings
│   ├── laplace_binding.cpp          # Laplacian filter bindings
│   ├── susan_binding.hpp, .cpp      # SUSAN bindings (le_imgproc_contrib)
│   ├── rcmg_binding.hpp, .cpp       # RCMG bindings
│   ├── image_operator_binding.cpp   # Image operator bindings
│   ├── quadrature_binding.cpp       # Quadrature filter bindings
│   ├── module_le_imgproc.cpp        # PYBIND11_MODULE entry point
│   └── module_le_imgproc_contrib.cpp # le_imgproc_contrib entry point
├── tests/
│   ├── test_filter_binding.cpp      # C++ unit tests
│   ├── test_le_imgproc.py           # Python integration tests
│   ├── test_rcmg.py                 # Tests of the RCMG classes
│   └── test_le_imgproc_contrib.py   # Tests of le_imgproc_contrib
├── BUILD.bazel
└── README.md
```

### Binding Layer Design

- **`project_pybind_library`** (`imgproc_python_pybind`): Reusable C++ binding code linked by other modules
- **`project_pybind_module`** (`le_imgproc`): The actual Python extension (`.so`)
- **Trampoline classes**: Enable Python subclassing of `FilterI`, `GradientI`, `LaplaceI`. Call `super().__init__()` and override methods under their Python names, such as `magnitude_range`
- **Zero-copy conversion**: Uses `cvnp` for bidirectional `cv::Mat` ↔ numpy conversion
- **Preset templates**: Each concrete class is instantiated for multiple type combinations

## See Also

- [le_edge](../../edge/python/README.md) — edge detection (uses imgproc gradients)
- [le_geometry](../../geometry/python/README.md) — geometric primitives and drawing
- [le_lsd](../../lsd/python/README.md) — line segment detection
- [le_eval](../../eval/python/README.md) — performance benchmarking
- [Filter demo](../../../examples/imgproc/python/filter_demo.py) — runnable example script
