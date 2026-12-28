# Proposal

## Why

The web Line Analyzer changes and optimizes lines, but it cannot show why a
line lies where it does. The Line Analyzer application shows the quality of a
line as a 3D surface, the gradient as arrows over the image, and the profile of
a line in detail. The web version needs the three before it can replace the
application.

## What Changes

- **Quality surface.** The mean gradient magnitude of a selected line over a
  grid of shifts and rotations, as the application's 3D profile plot, with the
  current position and the one the precision optimizer finds marked. The page
  draws it on a 2D canvas, filled and meshed, and the mouse rotates it.
- **Gradient arrows.** Arrows of the Sobel gradient over the image, one per
  square block of pixels, above a threshold.
- **Full profile.** Across the line: mean and deviation over offsets, and the
  cross-section at one position. Along the line: the values themselves. With a
  range, a sampling, an interpolation, and the values at one point.
- New in the libraries, with Python bindings: `PrecisionOptimize::surface`,
  `gradient_arrows`, `line_samples`, and an interpolation for `line_profile`.
  The gradient and optimizer bindings release the Python interpreter lock.

Non-goals:

- The application's other plot styles, coordinate styles and view-fitting
  buttons, and its fast interpolation and sample-count modes.
- The arrows of the application's direction and phase modes, and a choice of
  arrow color.
- A 3D surface of the image; the application has none.
- Changing what the Qt application does.

Depends on the change `add-analyzer-line-optimizers`.

## Capabilities

### New Capabilities
- none

### Modified Capabilities
- `analyzer-core`: the quality surface, the gradient arrows and the points of a
  line, answered as arrays
- `analyzer-viewer`: the three views in the front end

## Impact

- `libs/algorithm/`: `precision_optimize.hpp`, its tests and bindings
- `libs/imgproc/`: a new header for the arrows, its test and binding; the
  gradient binding
- `libs/geometry/python/`: the profile bindings and their tests
- `python/lsfm_analyzer/`: `session.py`, `protocol.py`, `benchmark.py`,
  `web/viewer.ts` and `static/viewer.js`, tests, `README.md`
- No new dependency; every library touched is MIT
- Documents made stale: `libs/algorithm/README.md`,
  `libs/algorithm/python/README.md`, `libs/imgproc/README.md`,
  `libs/imgproc/python/README.md`, `libs/geometry/python/README.md`,
  `python/lsfm_analyzer/README.md`, `docs/internal/backlog.md`
- Lister terms: `PrecisionOptimize`, `line_profile`, `lsfm_analyzer`,
  `AnalyzerWidget`, `SobelGradient`

## Interfaces

What each task builds, by its number in `tasks.md`.

- 1.1: `PrecisionOptimize::surface(magnitude, line, shift_samples, rotation_samples)` evaluates the mean the optimizer maximizes, with the same interpolation and sampling, over `search_range_d` and `search_range_r` (ends included; rows are rotations, columns shifts, `double`), and returns beside the grid the value at (0, 0) and the shift, rotation in degrees and value the optimizer finds from there. The binding releases the lock for it and for `optimize_line` and `optimize_all`; a thread test as in `libs/lsd/python/tests/test_le_lsd.py` covers it. The rows of the grid are evaluated in parallel with `cv::parallel_for_`, and a cell whose line has no sample in the image is 0, as the optimizer reads it.
- 1.2: `gradient_arrows(gx, gy, magnitude, cell, threshold, scaled)` returns a `float32` array (n, 4) of x1, y1, x2, y2 in pixel coordinates (pixel (x, y) centered at (x, y)). A block averages gx, gy and magnitude over the pixels it has, and is kept where the mean magnitude is above the threshold and the mean gradient is not zero. An arrow runs from center - v to center + v; v is the mean gradient over the largest mean-gradient length of all blocks, or the unit vector without scaling, times cell / 2. The binding releases the lock, and so does `process` of the Sobel, Scharr and Prewitt gradients. gx and gy are of any of `int16`, `int32`, `float32` or `float64` (the Sobel gradient gives `int16`, its magnitude `float32`).
- 1.3: `line_samples(image, segment, positions, offsets, interpolation="bilinear")` returns (len(offsets), len(positions)) values; positions are distances from the segment's start. NaN where the interpolator cannot read, as `imgproc/mean.hpp` bounds it. `line_profile` gains `interpolation` with the same four names, its results with the default unchanged. At most ten million values.
- 2.1: `Session.quality_surface(line, shift=1, rotation=1, samples=41, interpolation="bilinear", move=None)`; op `surface`. shift is above 0 and at most 20, rotation above 0 and at most 45, samples odd from 3 to 101. The session keeps the Sobel gradient of the prepared image until that image changes.
- 2.2: `Session.gradient_arrows(cell=1, threshold=10, scaled=True)`; op `arrows`; cell is from 1 to 100, threshold at least 0. The benchmark also prints the time of an `arrows` request at 2 megapixels and of a `surface` request with 41 and 101 samples; record them in the Outcome and in the README's speed section.
- 2.3: `Session.line_samples(line, positions, offsets, layer=None, interpolation="bilinear", move=None)`; op `line_samples`, array `values`. A position counts from the row's first end point, also where the library's segment runs the other way. `profile` takes `step` (above 0) and `interpolation`.
- 3.1: A checkbox beside `shown`, off at first, with cell, threshold and scaling. Green, drawn in WebGL from one instance of four floats per arrow, stem and two head strokes a quarter as long, 0.4 rad to each side. Asked again when the prepared image or a value changes, not on a detection.
- 3.2: The profile figure has the values range (5 px, up to 50), offsets per pixel (1, up to 40), sample distance (1 px) and interpolation (bilinear), and a position slider. Across: mean, deviation band and, in red, the cross-section at the position. Along: values at offset 0, one every sample distance, the position marked. Beside them the value at the position on the line. A line across the range marks the position in the image. A pointer that is being dragged is not queued behind: one request runs, then the latest one.
- 3.3: The figure switches between `Profile` and `Surface`. Surface: values shift, rotation, samples and interpolation; cells painted back to front on a 2D canvas, colored by height, with mesh lines, labeled axes and the least and largest value; the current and the optimizer's best position marked and written as text; dragging turns azimuth and elevation, **Reset view** restores them; turning asks the server for nothing. The backlog's entry for this step is removed. Surface requests are not queued behind one another either.

## Decisions

- The surface's value is what `Optimize position` maximizes: the mean of the
  linear Sobel magnitude of the prepared image, a sample every pixel, without
  the application's fast mean or its other magnitude sources, so that surface
  and tool agree.
- It spans ±1 px and ±1 degree in 41 samples each, the application's defaults;
  up to ±20 px, ±45 degrees, as the tool, and 101 samples.
- The marked best position is the optimizer's result within the plotted ranges,
  where `Optimize position` with the same values would put the line. A sample of
  the grid can be higher than it.
- One drawing style: filled cells colored by height, with mesh lines.
- Arrows are the application's `Gx and Gy` mode with its defaults: blocks of 1
  pixel, threshold 10, length by magnitude. The page starts with blocks of 8
  pixels, so that the arrows can be read with the image fitted. Both components are divided by the
  largest gradient, not each by its own maximum as the application does, which
  turns arrows away from the gradient. A block cut by the border averages the
  pixels it has. They are off until asked for.
- An arrow travels as four 32-bit floats; the page's shader draws its head.
- "Along" is a plot of the values on the line itself. The application has none;
  "across" with its cross-section is the application's.
- The profile keeps the page's present sampling as its default: ±5 px, one
  offset per pixel, a sample every pixel, bilinear. It samples the shown image
  or layer. The position is a share of the line's length from its first end
  point, kept from line to line.
- Profile balanced: small C++ additions in three libraries with their tests, on
  an established Python and front-end design.
