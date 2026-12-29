# Image Processing Library

Low-level image processing algorithms for edge and line detection, including gradient computation, filtering, quadrature analysis, and phase congruency.

## Overview

The `imgproc` library provides foundational image processing components:

- **Gradient & Derivative**: Various derivative operators (Sobel, Scharr, Prewitt, Gaussian)
- **Magnitude & Direction**: Gradient magnitude and direction computation
- **Interpolation**: Sub-pixel interpolation (nearest, bilinear, bicubic, Lanczos)
- **Laplacian**: Laplacian of Gaussian and simple Laplacian operators
- **Quadrature Filters**: Local energy computation with even/odd filter pairs
- **Phase Congruency**: Multi-scale edge detection invariant to contrast
- **Special Filters**: SUSAN, RCMG color gradient, steerable filters

> **License note:** `susan.hpp` (SUSAN: Crown Copyright, research use only)
> and `pc_matlab.hpp` (MATLAB Coder phase congruency: academic license) wrap third-party code that is not
> MIT licensed. They are in the separate target
> `//libs/imgproc:lib_imgproc_contrib`;
> `lib_imgproc` does not link them. See
> [third-party/contrib](../../third-party/contrib/README.md).

### Gradient Pipeline

```
  ┌──────────┐     ┌────────────┐     ┌─────────────┐
  │  Input    │────→│ Derivative │────→│  Magnitude   │
  │  Image    │     │  (Gx, Gy)  │     │  & Direction │
  └──────────┘     └────────────┘     └─────────────┘
                    Sobel/Scharr/            │
                    Gauss/Prewitt       ┌────┴────┐
                                        │         │
                                        ▼         ▼
                                   magnitude  direction
                                   (strength) (angle)
```

### Derivative Operators

Each operator uses a different convolution kernel to approximate the image derivative:

```
  Sobel (3×3):         Scharr (3×3):        Gaussian:
  ┌────────────┐       ┌────────────┐       Smooth then
  │ -1  0  +1  │       │ -3   0  +3 │       differentiate
  │ -2  0  +2  │       │ -10  0 +10 │       (scale-space)
  │ -1  0  +1  │       │ -3   0  +3 │
  └────────────┘       └────────────┘
  (standard, any       (optimized for       (σ-parameterized,
   kernel size)         rotational sym.)     multi-scale)
```

### Magnitude Norms

```
  Euclidean:   |∇I| = √(Gx² + Gy²)     — true magnitude
  Quadratic:   |∇I| = Gx² + Gy²         — faster (no sqrt)
  Absolute:    |∇I| = |Gx| + |Gy|       — L1 norm (fastest)
```

## Components

### Derivative Operators

Compute image gradients using various convolution kernels.

```cpp
#include <imgproc/derivative.hpp>

cv::Mat image = cv::imread("image.png", cv::IMREAD_GRAYSCALE);
cv::Mat gx, gy;

// Sobel derivative (configurable kernel size)
lsfm::SobelDerivative<uchar, short> sobel(3);
sobel.process(image, gx, gy);

// Scharr derivative (optimized 3x3)
lsfm::ScharrDerivative<uchar, short> scharr;
scharr.process(image, gx, gy);

// Gaussian derivative (scale-space)
lsfm::GaussianDerivative<uchar, short> gauss(5, 3.0, 1.0);
gauss.process(image, gx, gy);

// Get max response for normalization
auto dm = sobel.max();  // DerivativeMax{max_1st, max_2nd, max_3rd}
```

A Sobel kernel of 7 taps or more from an 8-bit image to `short` is scaled, because its
largest response does not fit: a step of one gray value gives 128, one of 255 gives
32640. With 3 and 5 taps a step of one gray value gives 4 and 48.

### Gradient Interface

Unified interface for gradient computation with magnitude and direction.

```cpp
#include <imgproc/gradient.hpp>
#include <imgproc/derivative_gradient.hpp>

// Derivative-based gradient
lsfm::DerivativeGradient<uchar, short, int, float,
    lsfm::SobelDerivative,
    lsfm::QuadraticMagnitude,
    lsfm::Direction> gradient;

gradient.process(image);
cv::Mat mag = gradient.magnitude();     // Gradient magnitude
cv::Mat dir = gradient.direction();     // Gradient direction (-PI to PI)
cv::Mat gx = gradient.gx();             // X derivative
cv::Mat gy = gradient.gy();             // Y derivative
```

### Magnitude Operators

Different norms for computing gradient magnitude.

```cpp
#include <imgproc/magnitude.hpp>

// Euclidean magnitude: sqrt(gx² + gy²)
lsfm::Magnitude<short, float>::process(gx, gy, mag);

// Quadratic magnitude: gx² + gy² (faster, no sqrt)
lsfm::QuadraticMagnitude<short, int>::process(gx, gy, qmag);

// Absolute magnitude: |gx| + |gy| (L1 norm)
lsfm::AbsoluteMagnitude<short, int>::process(gx, gy, amag);
```

### Direction Computation

Compute gradient direction from derivatives.

```cpp
#include <imgproc/direction.hpp>

cv::Mat dir;

// Precise direction: atan2 (-PI to PI)
lsfm::Direction<short, float>::process(gx, gy, dir);

// Fast direction: cv::fastAtan2 (0 to 360 degrees)
lsfm::FastDirection<short, float>::process(gx, gy, dir);
```

### Gradient Arrows

`gradient_arrows` turns a gradient into arrows to draw over the image: one per
block of `cell` x `cell` pixels, cut by the right and lower border, along the
block's mean gradient. A block is kept if its mean magnitude is above the
threshold and its mean gradient is not zero. The arrow runs from center - v to
center + v, pointing from dark to bright, with v the mean gradient over the
largest mean-gradient length of all blocks (kept or not), or over its own length
without scaling, times `cell / 2`; so no arrow is longer than a block is wide.

```cpp
#include <imgproc/gradient_arrows.hpp>

// CV_32F, one row x1, y1, x2, y2 per arrow; pixel (x, y) is centered at (x, y)
cv::Mat arrows = lsfm::gradient_arrows(gx, gy, mag, /*cell=*/8, /*threshold=*/10, /*scaled=*/true);
```

gx, gy and the magnitude have one size and one channel of `int16`, `int32`,
`float32` or `float64`; another type or size, or a cell below 1, throws
`std::invalid_argument`.

`angle_arrows(angle, weight, cell, threshold, scaled)` draws an angle of each
pixel in the same way, such as the phase of a quadrature filter with its energy
as weight. A block's angle is that of the sum of its unit vectors, each weighted
by its weight, and its mean weight takes the place of the magnitude and of the
gradient's length. An angle of 0 points right, pi / 2 down.

### Interpolation

Sub-pixel value interpolation with various methods.

```cpp
#include <imgproc/interpolate.hpp>

// Nearest neighbor
float val = lsfm::NearestInterpolator<float, uchar>::get(img, 10.5f, 20.3f);

// Bilinear interpolation
float val = lsfm::LinearInterpolator<float, uchar>::get(img, 10.5f, 20.3f);

// Bicubic interpolation
float val = lsfm::CubicInterpolator<float, uchar>::get(img, 10.5f, 20.3f);

// Lanczos interpolation
float val = lsfm::Lanczos3Interpolator<float, uchar>::get(img, 10.5f, 20.3f);

// With border handling
float val = lsfm::LinearInterpolator<float, uchar>::get(
    img, x, y, cv::BORDER_REFLECT_101);
```

### Quadrature Filters

Compute local energy using even/odd filter pairs (Hilbert transform pairs).

```cpp
#include <imgproc/quadratureG2.hpp>
#include <imgproc/quadratureLGF.hpp>
#include <imgproc/quadratureS.hpp>
#include <imgproc/quadratureSF.hpp>

// Steerable G2/H2 quadrature (spatial domain, separable)
lsfm::QuadratureG2<uchar, float> g2(0, 255, 9, 0.67);
//                                   ^    ^   ^   ^
//                         int_lower  int_upper kernel_size kernel_spacing

// Log-Gabor quadrature (frequency domain via FFT)
lsfm::QuadratureLGF<uchar, float> lgf(0, 255, 5.0, 0.55);
//                                     ^    ^   ^     ^
//                           int_lower  int_upper waveLength sigmaOnf

// Difference of Poisson quadrature (spatial domain)
lsfm::QuadratureS<uchar, short, float> qs(0, 255, 5, 0.67, 1.0, 1.0, 2.0);
//                                         ^    ^  ^   ^     ^    ^     ^
//                               int_lower int_upper ks spacing scale scale muls

// Difference of Poisson quadrature (frequency domain via FFT)
lsfm::QuadratureSF<uchar, float> qsf(0, 255, 0.67, 1.0, 2.0);
//                                    ^    ^   ^     ^    ^
//                          int_lower int_upper spacing scale muls

g2.process(image);
cv::Mat even = g2.even();         // Even (symmetric) response
cv::Mat odd = g2.odd();           // Odd (antisymmetric) magnitude
cv::Mat energy = g2.energy();     // Local energy
cv::Mat phase = g2.phase();       // Local phase
cv::Mat dir = g2.direction();     // Orientation
cv::Mat lap = g2.laplace();       // Laplacian (alias for even)
```

### Phase Congruency

Multi-scale edge detection based on phase alignment.

```cpp
#include <imgproc/pc_lgf.hpp>

// Log-Gabor based phase congruency
lsfm::PCLGFMono<uchar, float, float, float, float> pc(
    0, 255,     // intensity range
    4,          // scales
    0.65,       // sigmaOnF
    0.55,       // mult
    3.0         // minWaveLength
);

pc.process(image);
cv::Mat pcMap = pc.phaseCongruency();  // Phase congruency [0,1]
cv::Mat energy = pc.energy();           // Local energy
cv::Mat phase = pc.phase();             // Local phase
```

`PCLgf` (`imgproc/pc_lgf.hpp`) and `PCSqf` (`imgproc/pc_sqf.hpp`) take 1 to 16
scales, `grad_numScales`, and throw `cv::Exception` for any other number: every
scale costs a filter of the image's size.

### Laplacian Operators

Second-order derivative filters.

```cpp
#include <imgproc/laplace.hpp>

// Simple 3x3 Laplacian
lsfm::LaplaceSimple<uchar, short> laplace;
laplace.process(image);
cv::Mat lap = laplace.laplace();

// Laplacian of Gaussian (LoG)
lsfm::LaplaceGaussian<uchar, float> log(5, 3.0);
log.process(image);
```

### Color Gradient

Two colors of the same brightness share an edge that the gray image does not
show. `ColorSobelDerivative` takes the Sobel gradients of all channels and
combines them into one: the direction in which the color changes most, and the
root mean square of the channels' changes along it. On an image with equal
channels, or with one, it returns the Sobel derivative, so thresholds keep
their meaning.

```cpp
#include <imgproc/derivative_gradient.hpp>

using ColorGradient = lsfm::DerivativeGradient<uchar, short, int, float,
                                               lsfm::ColorSobelDerivative,
                                               lsfm::QuadraticMagnitude>;
ColorGradient gradient;
gradient.process(cv::imread("image.png"));

// The same gradient in a line segment detector (needs lsd/lsd_cc.hpp)
lsfm::LsdCC<float, lsfm::Vec2, lsfm::Vec2i, ColorGradient> lsd;
lsd.detect(cv::imread("image.png"));
```

### RCMG Color Gradient

Robust Color Morphological Gradient for gray and multi-channel images, after
[Evans and Liu (2006)](https://doi.org/10.1109/TIP.2005.864164). The magnitude is the
largest distance between two pixels of the mask. The rejection removes the two
pixels that are furthest apart first, as often as given, which suppresses noise. The
paper recommends 1 or 2 for a 3x3 mask and 4 to 9 for a 5x5 mask.

```cpp
#include <imgproc/rcmg.hpp>

cv::Mat colorImage = cv::imread("image.png");

// 3-channel color gradient
lsfm::RCMGradient<uchar, 3, short, int, float> rcmg(
    3,              // mask size
    1,              // rejection
    cv::NORM_L2SQR  // color norm
);

rcmg.process(colorImage);
cv::Mat mag = rcmg.magnitude();
cv::Mat dir = rcmg.direction();
```

The direction is that of the line through the two pixels, from left to right: it has no
sign, because no color comes before another. All results are 0 in a margin of half the
mask size, because the operator needs the whole mask inside the image.

The mask is at most 15, and a larger one throws `cv::Exception`. On a color image
every rejected pair is another search over all pairs of the mask, so `process` also
throws for more than 4 rejected pairs at a mask of 15, 8 at 13 and 17 at 11. Up to a
mask of 9, and on gray images, any number is taken.

### Image Pyramid

Multi-scale image representation.

```cpp
#include <imgproc/pyramid.hpp>

// Create pyramid with automatic scale count
lsfm::Pyramid<float> pyr(image, 0);  // 0 = auto

// Access pyramid levels
for (size_t i = 0; i < pyr.size(); ++i) {
    cv::Mat level = pyr[i];
}

// Create pyramid with fixed scale count
lsfm::Pyramid<float> pyr4(image, 4);
```

### Gaussian Kernels

Generate Gaussian kernels and derivatives.

```cpp
#include <imgproc/gaussian.hpp>

// Gaussian kernel (size=5, range=3)
cv::Mat_<float> g = lsfm::gaussian<float>(5, 3.0f);

// First derivative of Gaussian
cv::Mat_<float> g1 = lsfm::gaussianD1<float>(5, 3.0f);

// Second derivative of Gaussian (LoG)
cv::Mat_<float> g2 = lsfm::gaussianD2<float>(5, 3.0f);
```

## Headers

### Core

| Header | Description |
|--------|-------------|
| `filter.hpp` | Base filter interface (`FilterI`, `FilterData`) |
| `gradient.hpp` | Gradient interface (`GradientI`) |
| `derivative.hpp` | Derivative operators (Sobel, color Sobel, Scharr, Prewitt, Gaussian) |
| `derivative_gradient.hpp` | Derivative-based gradient implementation |
| `magnitude.hpp` | Magnitude operators (L1, L2, L2²) |
| `direction.hpp` | Direction computation (precise, fast) |
| `gradient_arrows.hpp` | One arrow per block along the mean gradient or angle |
| `laplace.hpp` | Laplacian operators |

### Interpolation

| Header | Description |
|--------|-------------|
| `interpolate.hpp` | Sub-pixel interpolation (nearest, linear, cubic, Lanczos) |

### Quadrature & Phase Congruency

| Header | Description |
|--------|-------------|
| `quadrature.hpp` | Quadrature filter interface |
| `quadratureLGF.hpp` | Log-Gabor quadrature filter (frequency domain) |
| `quadratureG2.hpp` | Steerable G2/H2 Gaussian quadrature (spatial domain) |
| `quadratureS.hpp` | Difference of Poisson quadrature (spatial domain) |
| `quadratureSF.hpp` | Difference of Poisson quadrature (frequency domain) |
| `phase_congruency.hpp` | Phase congruency interface |
| `pc_lgf.hpp` | Log-Gabor phase congruency |
| `pc_sqf.hpp` | Steerable phase congruency |
| `pc_matlab.hpp` | MATLAB-compatible phase congruency (`lib_imgproc_contrib`) |

### Utilities

| Header | Description |
|--------|-------------|
| `gaussian.hpp` | Gaussian kernel generation |
| `polar.hpp` | Polar coordinate conversion |
| `mean.hpp` | Mean filter operators |
| `pyramid.hpp` | Multi-scale image pyramid |

### Specialized

| Header | Description |
|--------|-------------|
| `rcmg.hpp` | Robust Color Morphological Gradient |
| `morphological_gradient.hpp` | The computation behind `rcmg.hpp` |
| `susan.hpp` | SUSAN edge/corner detector (`lib_imgproc_contrib`) |
| `steerable.hpp` | Steerable filter basis functions |
| `image_operator.hpp` | Generic image operators |
| `gradient_adapter.hpp` | Gradient adapter for other filters |

## Type Parameters

Most classes are templated for flexibility:

| Parameter | Description | Typical Values |
|-----------|-------------|----------------|
| `IT` | Input image type | `uchar`, `short`, `float` |
| `GT` | Gradient/derivative type | `short`, `float`, `double` |
| `MT` | Magnitude type | `int`, `float`, `double` |
| `DT` | Direction/phase type | `float`, `double` |
| `ET` | Energy type | `float`, `double` |

**Recommendations:**

- 8-bit images: `IT=uchar`, `GT=short`, `MT=int`
- 16-bit images: `IT=short`, `GT=float`, `MT=float`
- Float images: Use same type throughout

## Build

```bash
# Bazel
bazel build //libs/imgproc:lib_imgproc
bazel test //libs/imgproc:test_gradient
```

## Dependencies

- **OpenCV**: core, imgproc modules
- **geometry**: Point types
- **utility**: Range, ValueManager

## See Also

- [edge](../edge/README.md) - Edge detection using gradient operators
- [lsd](../lsd/README.md) - Line segment detection
- [geometry](../geometry/README.md) - Geometric primitives
- [algorithm](../algorithm/README.md) - Parameter optimization and continuity optimization
- [utility](../utility/README.md) - Core utilities
- [Resources](../../resources/README.md) - Datasets, presets, and ground-truth data
- [Image Processing Examples](../../examples/imgproc/README.md) - Usage examples
- [Main README](../../README.md) - Project overview

## Evaluation & Benchmarks

- [Performance Benchmarks](../../evaluation/performance/README.md) - Gradient operator and FFT timing
- [Thesis Evaluations](../../evaluation/thesis/) - Gradient orientation, noise robustness, filter analysis, color processing
