# GPU Library

The runtime switch between the CPU and CUDA. The library decides, for each piece
of work, whether it runs on the CPU or on the GPU, from a policy a program or
its environment sets and, where a calibration exists, from what was measured on
the machine. The stages that have a CUDA path ask `choose_backend` which one to
take: the gradient (`SwitchedGradient`), the edge source of the line detectors
(`SwitchedEdgeSource`), the frequency-domain operators (`SwitchedQuadratureLgf`,
`SwitchedPhaseCongruency`), the LBD and the left-right line descriptor
(`SwitchedLbd`, `SwitchedLrDescriptor`), the brute-force descriptor matcher
(`SwitchedMatcher`), the stereo and motion line filters
(`SwitchedStereoLineFilter`, `SwitchedMotionLineFilter`), the whole stereo and motion
line matchers (`SwitchedStereoLineMatcher`, `SwitchedMotionLineMatcher`), and a whole
line detector (`LsdChains`), which `LineStream` runs in the background for the frames of a video. The
command that measures the crossovers is in this package too.

Its public headers name no CUDA type, and it builds and runs without CUDA, where
the GPU is never available and every choice is the CPU. CUDA is a Bazel feature
([CUDA](../../docs/BAZEL.md#cuda)).

## Overview

| Component | Header | Description |
|---|---|---|
| **BackendPolicy** | `gpu/backend.hpp` | Mode (`auto`, `cpu`, `cuda`), `min_pixels` and the CUDA device |
| **choose_backend** | `gpu/backend.hpp` | The CPU or CUDA for one piece of work, with the reason |
| **BackendContext** | `gpu/backend.hpp` | What the machine offers: a usable device, the calibration, where warnings go |
| **Calibration** | `gpu/calibration.hpp` | Timed CPU and GPU runs per operation, the crossover found in them, and their JSON file |
| **SwitchedGradient** | `gpu/gradient.hpp` | The Sobel, Scharr or Gaussian gradient of an 8-bit image, on the CPU or on a CUDA device as the policy decides per image |
| **SwitchedEdgeSource** | `gpu/edge_source.hpp` | A detector's edge source (gradient, and non-maximum suppression or the zero crossings of a Laplacian, seeds) on the CPU or on a CUDA device as the policy decides per image |
| **SwitchedQuadratureLgf** | `gpu/frequency.hpp` | The Log-Gabor quadrature filter of an 8-bit image, on the CPU or on a CUDA device as the policy decides per image |
| **SwitchedPhaseCongruency** | `gpu/frequency.hpp` | The phase congruency of `PCLgf` or `PCSqf`, switched the same way |
| **SwitchedMatcher** | `gpu/matcher.hpp` | The nearest `float` descriptors by L2 distance, searched on the CPU or on a CUDA device as the policy decides per call |
| **SwitchedLbd** | `gpu/lbd.hpp` | The LBD descriptors of line segments from their gradient images, computed on the CPU or on a CUDA device as the policy decides per call |
| **SwitchedLrDescriptor** | `gpu/lr_descriptor.hpp` | The left-right descriptors of line segments from their gradient images and the image, computed on the CPU or on a CUDA device as the policy decides per call |
| **SwitchedStereoLineFilter** | `gpu/line_filter.hpp` | The candidate pairs of the lines of a rectified stereo image pair, chosen on the CPU or on a CUDA device as the policy decides per call |
| **SwitchedMotionLineFilter** | `gpu/line_filter.hpp` | The same for the lines of two frames of a video |
| **SwitchedStereoLineMatcher** | `gpu/line_matcher.hpp` | The matches of the lines of a rectified stereo image pair, from the candidate pairs to the check of both directions on the CPU or on a CUDA device as the policy decides per call |
| **SwitchedMotionLineMatcher** | `gpu/line_matcher.hpp` | The same for the lines of two frames of a video |
| **LsdChains** | `gpu/lsd_chains.hpp` | A line segment detector that links edge pixels by local rules, from the image to the segments on the CPU or on a CUDA device as the policy decides per image |
| **DeviceImageView**, **DeviceStream** | `gpu/device_view.hpp` | An image that is on the device already, and the CUDA stream the work runs on |
| **LineStream** | `gpu/line_stream.hpp` | Detects the segments of `LsdChains` frame after frame in the background, for a camera or a video, with their LBD descriptors where asked for |
| **calibrate_gradient** | `gpu/calibrate.hpp` | Times the CPU and the GPU gradient over image sizes and returns the `Calibration` of the device |
| **calibrate_edges** | `gpu/calibrate.hpp` | Times the edge sources of the Sobel, Scharr and Laplace kind the same way and adds them to the device's `Calibration` |
| **calibrate_frequency** | `gpu/calibrate.hpp` | Times the frequency operators the same way and adds them to the device's `Calibration` |
| **calibrate_matching** | `gpu/calibrate.hpp` | Times the CPU and the GPU matcher over descriptor counts and returns the `Calibration` of the device |
| **calibrate_lbd** | `gpu/calibrate.hpp` | Times the CPU and the GPU LBD descriptor over the same counts and adds it to the device's `Calibration` |
| **calibrate_lr** | `gpu/calibrate.hpp` | The same for the left-right descriptor |
| **calibrate_stereo_filter** | `gpu/calibrate.hpp` | The same for the stereo line filter |
| **calibrate_motion_filter** | `gpu/calibrate.hpp` | The same for the motion line filter |
| **calibrate_stereo_matcher** | `gpu/calibrate.hpp` | The same for the stereo line matcher |
| **calibrate_motion_matcher** | `gpu/calibrate.hpp` | The same for the motion line matcher |
| **calibrate_lsd_chains** | `gpu/calibrate.hpp` | The same for `LsdChains`, over image sizes |
| **lsfm_gpu_calibrate** | `apps/gpu_calibrate.cpp` | The command that runs them all and writes the file the policy reads |
| **OnceWarner** | `gpu/once_warner.hpp` | Prints each warning once, so a loop over frames reports a fallback once |
| **DeviceMemoryPool** | `gpu/device_memory_pool.hpp` | A `std::pmr::memory_resource` that reuses the freed blocks of another one |
| **cuda_memory** | `gpu/device_memory_pool.hpp` | A CUDA device's memory as such a resource |
| **device_nonzero_indices** | `gpu/compaction.hpp` | The nonzero pixels of an 8-bit mask as row-major indices, listed on a CUDA device |

All code resides in the `lsfm` namespace.

## The choice

`choose_backend(policy, work, context)` takes the policy, the work (its
operation name, its size and whether its input is already on the GPU)
and what the machine offers:

| Mode | Choice |
|---|---|
| `cpu` | Always the CPU |
| `cuda` | CUDA when a device is usable, else the CPU |
| `auto` | The CPU without a usable device; CUDA for an input already on the GPU; otherwise CUDA exactly when the size reaches [the threshold](#the-threshold-of-auto) |

`kDefaultMinPixels` is 76 800 pixels, a 320x240 image: the smallest measured size
at which the calibration found every image operation it times faster on the GPU,
copies counted, on both measured cards, a GTX 1060 and an RTX A3000 Laptop
([results](../../evaluation/performance/README.md#measured-results)). The CPU
side of that comparison is the library's own single-threaded code. A slower card
may win only at larger sizes, or never: run `lsfm_gpu_calibrate` there.

An operation whose size counts something else can have a default threshold of its
own, which `default_min_pixels(operation)` gives: the line filters and the line
matchers have one, in pairs of lines, measured on the GTX 1060. For every other
operation it gives `kDefaultMinPixels`.

### Equal results and release builds

Where this page says that the GPU gives what the CPU gives, to the last bit or
pair for pair, it speaks of a build without fast-math: the default one and
`--config=safe`. `--config=release`, as the wheels are built, compiles this
repository's C++ code with fast-math, which reorders sums; the kernels are not
compiled with it. There the two can differ in the last digits, and a line, a pair
or a match right on a limit can be kept by one of them alone. Detected segments
have whole numbers as end points, so their descriptors often sample right between
two pixels: up to 3 of 100 values then differ by more than rounding, and a few
match distances with them ([how much](../../docs/results/gpu-speed.md#release-builds-differ)).
The tests that compare exactly allow for this in that build.

### The threshold of auto

For an input on the CPU, `auto` takes the threshold of the operation from the
calibration when it has one, and `min_pixels` otherwise. A `min_pixels` left at
`kDefaultMinPixels` stands for the operation's default threshold. A calibration
holds, per operation name such as `gradient.sobel.3`, timed samples (the size in
pixels, in descriptor pairs for matching, in line pairs for the line filters and
the line matchers, in
sampled pixels for the LBD descriptor or in sampled positions for the left-right
descriptor, CPU milliseconds, GPU milliseconds with the copies) and the crossover in them: the
smallest sampled size from which the GPU needs at most 95 % of the CPU time at
that size and at every larger one, or `never` where it does not win at the
largest. `Calibration::save` and `Calibration::load` write and read it as JSON;
a file whose stored crossover is not the one its samples give, or whose samples
are empty or repeat a size, is refused.

The calibration applied by default is the file named by `LSFM_CALIBRATION`, else
`lsfm/calibration.json` under `XDG_CONFIG_HOME`, `~/.config` or `APPDATA`. It
applies only on the device it was measured on, matched by name and compute
capability; a file of another device is ignored with a warning printed once. A
file named by `LSFM_CALIBRATION` must exist, and a file that is not a
calibration is an error that names it.

### Overrides

`BackendPolicy::from_environment()` reads `LSFM_BACKEND` (`auto`, `cpu` or
`cuda`), `LSFM_MIN_PIXELS` and `LSFM_CUDA_DEVICE`, and leaves a field at its
default where its variable is not set. A value that is not valid throws
`std::invalid_argument` naming the variable, so a typo cannot silently run on
the CPU. A program that builds its own `BackendPolicy` ignores the variables; one that
wants them calls `from_environment()`, and may change a field afterwards. An
empty value counts as set and is an error; only an unset variable keeps the
default.

`BackendContext::detect(policy)` probes the device and, in mode `auto` only,
loads the calibration, once per device and process; mode `cpu` touches no GPU. In mode `cuda` on a machine without a usable
device, the choice is the CPU and one warning goes to `std::cerr`.

## Images on the device, and streams

An image that is on a CUDA device already, say from a renderer, a camera driver or an
earlier stage, does not have to go through host memory. `gpu/device_view.hpp` has a view of
it, which owns nothing and names no CUDA type, and `DeviceStream`, which holds a
`cudaStream_t`:

```cpp
#include <gpu/device_view.hpp>

cv::cuda::GpuMat image = ...;                                       // CV_8UC1
cv::cuda::Stream stream(cudaStreamNonBlocking);
const auto view = lsfm::DeviceImageView::of(image);                 // no copy
const lsfm::DeviceStream on(stream.cudaPtr());

lsfm::LsdChains<float> detector(lsfm::BackendPolicy::from_environment());
detector.detect(view, on);                                          // returns when the segments are here
```

`LsdChains`, `LineStream::push`, `SwitchedGradient`, `SwitchedQuadratureLgf` and
`SwitchedPhaseCongruency` take a view, and each of them takes a stream for a host image too.
Their results are those of the same pixels in host memory. In mode `auto` the device is
taken for a view whatever its size, since nothing is copied. Where the policy takes the CPU,
or the device fails, the image is copied to the host first. A view is an image of its own: a
region of a larger device image is read without the pixels around it. A view of host memory,
or of memory of another device than the policy's, is refused with `std::invalid_argument`.

The image is read on the stream, after what was queued there before; whoever wrote it on
another stream or from the host orders that write before the call. The calls of `LsdChains`
return when the segments are in host memory, and `LineStream::push` returns once the copy of
the frame is queued, so work queued on the same stream afterwards may change the frame.

Work given a stream of its own runs there alone, so two detectors on two threads overlap.
Without one, everything runs on the default stream and they take turns, unless the program is
built with CUDA's per-thread default stream. A stream has to be non-blocking
(`cudaStreamNonBlocking`) to run beside the default one. `LineStream` detects on a
non-blocking stream of its own. The memory the kernels read is taken from a pool of the
object, so a stream given to one object has to outlive its calls and the reading of their results.
The switched gradient and the frequency-domain operators return before their work is done; a call
on another stream first waits on the host for what the object queued before, since both use the
same buffers.

How much this saves is in [the report](../../docs/results/gpu-device-input.md).

## The switched gradient

`SwitchedGradient` is a `GradientI<uchar, short, float, float>`: `gx` and `gy`
are `short`, the magnitude the `float` L2 norm and the direction `atan2` in
radians, as `DerivativeGradient` gives them. Per image it asks `choose_backend`
for the operation `gradient.<kind>.<taps>` (such as `gradient.sobel.3`) and runs
either that CPU class or the same separable filter on the device, with the
magnitude and the direction computed there too. The device path uses the kernels
of the CPU derivative class (`derivativeKernel()`, `smoothingKernel()`), so both
backends apply the same ones, and each result is downloaded when it is first read.

A kernel of more than 31 taps runs on the CPU in every mode, because OpenCV's
CUDA separable filters stop at 32. So does a Sobel kernel of 9 taps or more: it is
scaled to fit `short`, its weights have fractions, and a response can lie halfway
between two whole numbers, where the two backends could round differently. With 7
taps every response is a multiple of 1/5 and none comes close to the middle. A
kernel whose response can exceed 2^24, up to which the device's `float` sums are
exact, stays on the CPU as well: a Gaussian with a large `scale`. An image no larger
than the kernel's reach (half its taps) on a side also runs on the CPU: the GPU
filters reflect a border once, the CPU's periodically.
An image that is a region of a larger one runs on the CPU too, which reads the
pixels around the region from its parent. The device saturates the derivatives to
`short` before the magnitude and the direction, as the CPU does. The input is a host image or, as a
[view](#images-on-the-device-and-streams), one on the device; no header names a CUDA type.
The Gaussian's `scale` defaults to 100: the CPU class's default of 1 rounds a
`short` kernel to zero.

On a GPU the device path equals the CPU path in `gx` and `gy`, to 1e-5 relative in
the magnitude and to 1e-4 radians in the direction; that comparison is
`DeviceMatchesCpu` in `tests/test_switched_gradient.cpp`, which skips without a
device and runs on the GPU runners, where `LSFM_REQUIRE_CUDA_DEVICE=1` makes a
missing device a failure.
The requirements are in
[the gpu-gradient spec](../../openspec/specs/gpu-gradient/spec.md).

## The switched edge source

`SwitchedEdgeSource<CPU>` derives from a CPU edge source of `lib_edge` and takes
its place as the edge source type of a line detector, with the same options and
constructors:

```cpp
using Edges = lsfm::SwitchedSobelEdgeSource<float>;  // the detectors' default source, switched
lsfm::LsdEL<float, lsfm::Vec2, lsfm::Vec2i, Edges> detector;
detector.edgeSource().policy(lsfm::BackendPolicy::from_environment());
detector.detect(image);
detector.edgeSource().choice().reason;  // why it ran where it did
```

`CPU` is an `EdgeSourceGRAD` whose gradient is a `DerivativeGradient<uchar,
short, int, ...>` with `QuadraticMagnitude` and a Sobel, Scharr or Gaussian
derivative, and whose suppression is `FastNMS8` or `FastNMS4`; or an
`EdgeSourceLAPLACE`, described [below](#zero-crossings). Another type is
refused at compile time.

On the device the image is uploaded once; the derivatives, the squared magnitude,
the edge pixels and the seed list are computed there, and the direction map and
the seeds come back. `gx`, `gy`, the magnitude and a Laplacian follow when they are
first read, and the direction is then computed on the CPU. Every result is equal to
the CPU source's, the order of the seeds included.

What reads the edges next stays on the device too:

- `hysteresis()` and `hysteresis_binary()` link the weak edges to the seeds there,
  by labeling the connected edge pixels, and download the linked map.
  `hysteresis_edgels()` runs on the CPU, since the order of its indices is that of
  the CPU's search.
- `threshold(estimator)` gives what a `ThresholdOtsu<int, N, FT>` finds in the
  squared magnitude, from a histogram counted on the device, and `magnitudeMax()`
  finds the maximum there. Neither downloads the magnitude:

```cpp
// One more than the maximum, so that it has a bin. A magnitude that saturates stops at INT_MAX.
const int max = static_cast<int>(source.magnitudeMax());
const int range = max < std::numeric_limits<int>::max() ? max + 1 : max;
const int otsu = source.threshold(lsfm::ThresholdOtsu<int>(range));
```

If the device fails in one of these four, the CPU computes the result and the
context's warner says so once. For `threshold` and `magnitudeMax` the CPU needs the
magnitude: where it was not read before and cannot be downloaded either, they throw
`cv::Exception`. A histogram of more than 4096 bins is counted on the
CPU.

The policy is asked about `edges.<derivative>.<taps>`, such as `edges.sobel.3`, which
`operation()` gives. `lsfm_gpu_calibrate` times that one, `edges.scharr.3` and
`edges.sobel.3.laplace.3`; for another filter `auto` uses `min_pixels`. In every
mode the CPU runs:

- an image that is not `CV_8UC1`, is a region of a larger one or is not larger
  than the kernel's reach;
- a kernel of more than 31 taps, and a Sobel of 9 taps or more, for the rounding
  described [above](#the-switched-gradient);
- a kernel whose response to an 8-bit image can exceed 2^24, up to which the
  filters' `float` sums are exact, as that of a Gaussian whose `grad_scale` is too
  large for its size;
- `es_use_dir`, and an `nms_border` that leaves no pixel.

### Zero crossings

`SwitchedLaplaceEdgeSource<FT, LAPLACE, ZC>` finds edges where a Laplacian changes
its sign. `LAPLACE` is `LaplaceSimple` (the default), `LoG` or `LaplaceCV`, from
`uchar` to `short`, and `ZC` a `FastZC` for 8 or 4 directions:

```cpp
using Log = lsfm::LoG<uchar, short>;
lsfm::LsdEL<float, lsfm::Vec2, lsfm::Vec2i, lsfm::SwitchedLaplaceEdgeSource<float, Log>> detector;
detector.edgeSource().laplaceFilter().kernelScale(50);      // a `short` kernel of scale 1 is all but zero
detector.edgeSource().value("es_dir_ops", lsfm::ESDO_GXGY);  // look along the gradient
```

With `es_dir_ops` 0, the default, a crossing is looked for between a pixel and its
right and lower neighbor, and with 1 along the gradient. The policy is asked about
both filters, as in `edges.sobel.3.laplace.3` or `edges.sobel.3.LoG.5`.

What holds for the gradient source holds here, but for these points. The CPU also
runs `es_dir_ops` 2, and a Laplacian of more than 11x11 weights (7x7 on a CPU
without SSE3, where OpenCV turns to a DFT earlier) or whose response can exceed
2^24. `magnitudeMax()` is the maximum of the whole image, as the CPU source gives
it. A `float` Laplacian has no device path, because the rounding of OpenCV's
`float` sums depends on the CPU.

The requirements are in
[the gpu-edge-source spec](../../openspec/specs/gpu-edge-source/spec.md).

## The line chain detector

`LsdChains<FT>` is an `LsdBase<FT>`, a line segment detector like those of
[`lib_lsd`](../lsd/README.md), that runs on a CUDA device from the image to the
segments. Its settings have the names and the defaults of `LsdCC`'s:

```cpp
#include <gpu/lsd_chains.hpp>

lsfm::LsdChains<float> detector(0.004F, 0.012F, 10, 0, 2.F, 0, lsfm::BackendPolicy::from_environment());
detector.detect(image);
const auto& segments = detector.lineSegments();
detector.backend();        // where this image ran
detector.choice().reason;  // and why
```

| Setting | Named value | Default | Range |
|---|---|---|---|
| `thresholdLow` | `nms_th_low` | 0.004 | above 0, at most 1 |
| `thresholdHigh` | `nms_th_high` | 0.012 | the same, and not below `nms_th_low` |
| `minPixels` | `edge_min_pixels` | 10 | from 2 |
| `maxGap` | `edge_max_gap` | 0 | 0 to 32767 |
| `distance` | `split_error_distance` | 2 | 0 or more |
| `flags` | `line_flags` | 0 | 0 or `CC_CORNER_RULE` |
| `kernelSize` | `grad_kernel_size` | 3 | 3, 5 or 7 |

With `maxGap`, a chain whose last pixel has no neighbor to go on with looks up to so
many pixels further on for the start of another chain, and both become one. That
finds more of the long lines: on photos a gap of 2 or 3 pixels raises the recall by
about 0.01 at the same F1. `CC_CORNER_RULE`, the flag of `LsdCC`, cuts a chain where it
turns sharply, so that no segment runs around a corner. It raises the F1 and places
the ends better; with the default thresholds it costs a little recall
([measurements](../../evaluation/performance/README.md#the-line-chains-beside-lsdcc)).
`LsdCC`'s other two flags are refused: neither gained accuracy here.

Per image it asks `choose_backend` for the operation `lsd.chains` and the number of
pixels. Both backends find the same segments in the same order. A region of a
larger image runs on the CPU, which reads the pixels around it, and so does an
image no larger than the kernel's reach and one whose device run fails. A value
out of range, a color or a `float` image and one of more than 32767 rows or columns
are refused with `std::invalid_argument`. A range of pixels that spread equally in
every direction, such as the contour of a small disc, fits every line through its
center equally well and gives a horizontal one, as `LsdCC` does.

Only the segments come back from the device. `imageData()` is empty, and a
descriptor that needs the gradient takes it from a `SwitchedGradient`. It is no
switched `LsdCC`: its segments are close to that detector's and not the same ones
([comparison](../../evaluation/performance/README.md#the-line-chains-beside-lsdcc)).

### Points, chains and the line graph

`LsdChains<FT>` is an `LsdExt`, so the support of its segments is in host memory
after `detect`, on either backend: `points()` are the pixels of the chains,
`lineSupportSegments()` the range of them behind each segment and `segments()`
the chains themselves. `imageData("gx")` and `imageData("gy")` give the Sobel
derivatives the edges were found in; after a run on the device the first request
copies them. `LineGraphBuilder` therefore takes the detector as it takes `LsdCC`:

```cpp
#include <lsd/line_graph.hpp>

detector.detect(image);
const auto graph = lsfm::LineGraphBuilder<float>().build(detector);
```

In Python it is `detector.line_graph(le_lsd.LineGraphBuilder())`. Which junctions
this finds, compared with other detectors, is in the
[line graph report](../../docs/results/line-graph.md#other-detectors).

### Results that stay on the device

`detectToDevice` takes an image, on the host or on the device, and leaves what it finds in
device memory: the gradient, the edge map, the points, the chains and the segments.
`gpu/device_lines.hpp` has the handle, `DeviceLines`, which owns that memory and names no
CUDA type:

```cpp
const lsfm::DeviceLines lines = detector.detectToDevice(view, stream);
lines.waitOn(other);                        // work queued on `other` now sees the results
run_kernel(lines.gx(), lines.deviceSegments(), lines.segmentCount(), other);
const auto& segments = lines.lineSegments();  // copied to the host on request
```

Only single counters are read back during the detection. The memory stays until the last
copy of the handle is destroyed, also while the detector detects further images, and then
the detector uses it again; so keep the handle until the work that reads it is done. A
second detection may run on another stream. Only the device can do this, so there is no
fallback to the CPU: without a device the call throws `std::runtime_error`, and mode
`auto` takes the device whatever the size. `LineStream` does not give handles yet.

A handle pays off only when the work goes on on the device:
[the report](../../docs/results/gpu-device-lines.md) has the times.

### How the chains are linked

`gpu/detail/line_chains.hpp` holds the CPU form, whose every rule reads a
fixed neighborhood or one range of points, so that device kernels can give
exactly its result; `DeviceLineChains` in `gpu/detail/device_line_chains.hpp` runs
the kernels. Both are private to this package and promise no interface.

It takes the edges of an 8-bit image as `LsdCC` does, links them into chains,
and splits and fits the chains as `LsdCC` does: on the same chains both give the
same ranges. Only the linking differs, and with it the gap search and the corner rule.
`LsdCC` walks from one seed after another and takes a pixel out of play once a
chain has it, so what a chain finds depends on the chains before it. Here every
edge pixel claims at most one successor and keeps at most one of the pixels
that claim it, so the chains are the same in whatever order the pixels are
visited. A closed contour is cut before its first pixel in row-major order.

The suppression can leave a diagonal edge two pixels wide. `LsdCC` marks the
corner pixels beside a diagonal step as used; the chains go around those corners
and then lose every second one of a run, which leaves one side of the edge. A
chain is kept when enough points stay and one of its pixels, a removed corner
included, exceeds the upper threshold.

The gap search comes after the links between neighbors. A pixel that found no
successor steps on in its direction. After each step it looks at the pixel ahead and
at those one turn to either side, and claims the first one that has its own direction
and that no neighbor claims. An edge pixel in its way ends the search. Of several
claims on one pixel the shortest gap wins, then the straight one, then the first
claimant. `LsdCC` can also go on in the middle of a chain; here a chain is joined at
its first pixel only, since every pixel keeps one predecessor.

The corner rule reads the ordered chains, before the split. It compares the step
before the last one to a point with the step to the point and the two after it, and
cuts where these turn by more than 45 degrees, as `LsdCC` does. Around one corner
several points in a row can meet the rule, and only the first one cuts. The points
and chains of the result stay as they are; only the segments change.

The CPU form numbers the edge pixels and links them in stripes of rows on
OpenCV's threads. A pixel's links are written by the stripe that holds the pixel, a
chain by the stripe that holds its head, so the result does not depend on the
number of threads.

On a device, the edge pixels are numbered in row-major order. Each claims its
successor by an atomic maximum over a key of 64 bits that holds what decides
between two claimants, and the claims over gaps go into the same keys, at pixels no
neighbor claims. Then every pixel looks for the head of its chain and counts
the steps to it: in each pass it adds the look of the pixel it looks at, which at
least doubles the steps, and a list takes only the pixels without a head on to the
next pass. That takes about log2 of the longest chain's pixels in passes. When a
pass finishes no pixel, the rest lies on cycles, which are cut and ranked by
themselves. Chains that are too short or too weak are dropped, prefix sums place
the others in chain order, and the surplus corners go. The corner rule marks the
points it cuts before, and a compaction lists the pieces. The split goes level by
level: each point offers its distance to its range, which keeps the greatest by an
atomic maximum over the distance and the index. The fit reads the sums of a range
from integer prefix sums. The image goes up once, and the points, chains and
segments come back in one copy; besides, the host reads one counter per pass and
per level, and a few more. `LineChainsOnDevice` in `tests/test_line_chains.cpp`
holds the points, the chains and the ranges to those of the CPU form exactly and
the lines to 1e-4 rad and 1e-3 pixels, and skips without a device, or fails where
`LSFM_REQUIRE_CUDA_DEVICE=1` is set. `DeviceLineChains` refuses a region of a
larger image, and both forms a Sobel kernel of more than 7 taps. A build without
CUDA behaves as a machine without a device: `DeviceLineChains` throws
`std::out_of_range`.

`//evaluation/performance:compare_line_chains` measures what the difference in
the linking does to the segments
([results](../../evaluation/performance/README.md#the-line-chains-beside-lsdcc)).

## Line segments of a video

`LineStream<FT>` detects the segments `LsdChains` finds, frame after frame, on a
thread of its own:

```cpp
#include <gpu/line_stream.hpp>

lsfm::LineStreamSettings settings;  // the named values and defaults of LsdChains, and depth = 2
lsfm::LineStream<float> stream(settings, lsfm::BackendPolicy::from_environment());
while (camera.read(frame)) {
  if (!stream.push(frame)) ++dropped;             // copies the frame and returns
  while (stream.ready()) use(*stream.pop());      // the results that are done, in the order of the frames
}
while (const auto lines = stream.pop()) use(*lines);  // waits for the rest
```

A result has the segments, the number of the frame, the backend that ran with the
reason, and the milliseconds from the call of `push` to the segments. The backend is
chosen per frame as `LsdChains` does, under the same operation `lsd.chains`; without
a device the frames are detected on the CPU, in the background too.

The stream holds at most `depth` frames from `push` to `pop`. When it is full,
`push` returns false and takes nothing: whoever follows a camera drops the frame, and
whoever reads a file pops first. A second frame keeps the thread busy; more of them
only wait longer. Any thread may push or pop.

On a device, `push` copies the frame into page-locked memory and starts its upload on
a device stream that does not wait for the kernels of the frame in work. The
detection itself stays on the thread, which has to wait for the device some twenty
times per frame, because the kernels' passes end when a counter read back says so.
All buffers are kept while the frame size stays the same. A device that fails costs
nothing but time: the frame is detected on the CPU, from its copy in host memory. An
error of the CPU path is thrown by the `pop` of its frame. A region of a larger image
is copied and then detected as an image of its own, unlike in `LsdChains`.

With `descriptors` in the settings, a result also has the LBD descriptor of every
segment, one row of `CV_32FC1` per segment, which `SwitchedMatcher` takes:

```cpp
settings.descriptors = lsfm::LbdSpec{};      // 9 bands of 7 rows, 72 values per segment
...
const auto lines = stream.pop();
use(lines->segments, lines->descriptors);    // row i describes segment i
```

They are what `SwitchedLbd` gives for the segments and the Sobel derivatives of the
frame, with as many taps as the detection uses. A frame detected on a device is
described there: the kernels read the derivatives, the points and the fitted segments
the detection left in device memory, so no image and no line is uploaded for them, and
only the band sums come back. The line of a segment is computed on the device with the
operations `LineSegment<float>` uses, none of them fused, so the descriptors equal the
CPU's to the last bit in a build whose CPU code fuses none either. A frame detected on
the CPU is described by a `SwitchedLbd` with the stream's policy, since the descriptors
of a small frame can be faster on the device although its detection is not.
`descriptor_choice` says where they were computed. A device that fails in either stage
has the frame detected on the CPU.

The first frame on a device can take seconds: a build without code for the card's own
architecture leaves it to the driver to compile the kernels. Push one frame of the
camera's size and `pop` it before the camera starts, which also allocates the
detector's buffers.

`//evaluation/performance:measure_line_stream` plays frames at a camera's rate and
prints how long they took
([results](../../evaluation/performance/README.md#oxygen-line-segments-at-a-cameras-rate)).
The requirements are in
[the gpu-line-stream spec](../../openspec/specs/gpu-line-stream/spec.md).

## The switched frequency operators

`SwitchedQuadratureLgf` is a `Quadrature<uchar, float, float, float, float>` that
gives what `QuadratureLGF<uchar, float>` gives. `SwitchedPhaseCongruency` is a
`PhaseCongruency<uchar, float, float, float, float>` whose `PhaseCongruencySpec`
picks the CPU class it stands for: `pc_lgf` for `PCLgf` (Log-Gabor filters) or
`pc_sqf` for `PCSqf` (differences of Poisson kernels). Per image each asks
`choose_backend` for `frequency.<kind>.<number of scales>`, such as
`frequency.quadrature_lgf.1` or `frequency.pc_lgf.4`. The value ranges and the
thresholds are the CPU class's on both backends.

**What runs where.** On the CPU path the CPU class runs, so its results are the
class's own. On the device the image is uploaded, padded to the DFT size by
replicating its last row and column as the CPU does, and transformed by
`cv::cuda::DFT`; each scale multiplies the spectrum by its even and its odd
filter and transforms both back. Phase congruency sums the responses and the
amplitudes over the scales there, and every result, phase congruency included,
is computed on the card and downloaded when it is first read. The one exception
is the noise estimate (noise methods -1 and -2), which downloads the amplitude of
the first scale and runs the CPU operators' own `median` or `rayleighMode` on the
host; a fixed threshold downloads nothing. A
region of a larger image runs on the device and is filtered alone, as on the
CPU. A phase congruency bank of fewer than two scales runs on the CPU in every
mode, because the frequency spread divides by the number of scales less one. A
build without CUDA runs on the CPU in every mode, and an image the device fails
on runs on the CPU, with the reason in `choice()`.

**What the device keeps.** The filters, built on the host from the CPU classes'
own filter functions, and the transform plans are made for one image size and
reused until the size changes. Each scale holds two complex filters at the DFT
size, 16 bytes per pixel: about 33 MB per scale at 1920x1080 and 133 MB at
3840x2160, so four scales take about 530 MB at 3840x2160. The working images add
about 80 bytes per pixel, phase congruency about 36 more, and cuFFT takes its own
work area.

**Agreement with the CPU.** cuFFT and OpenCV's CPU transform round differently,
so the results agree within bounds rather than bit for bit: the even and both odd
responses and the energy within 1e-3 of the largest absolute value of the CPU's
result, the direction within 1e-2 radians where the CPU's odd magnitude is above
a tenth of its largest value and the phase where its energy is, and the phase
congruency within 1e-2 in at least 99 percent of the pixels.
`QuadratureDeviceMatchesCpu` and `PhaseCongruencyDeviceMatchesCpu` in
`tests/test_frequency.cpp` hold these bounds on a machine with a device, and skip
without one, or fail where `LSFM_REQUIRE_CUDA_DEVICE=1` is set. The same file also applies each filter bank with
OpenCV's CPU transform, phase congruency formula included, and compares that with
the CPU classes, which needs no device.

With noise method -2 the bound on phase congruency needs one thing more. The
Rayleigh mode is the center of the fullest of 50 bins of the amplitude, so where
two bins are almost equally full, rounding can make the two backends pick different
ones. Their noise thresholds, and with them the phase congruency, then differ.

## The switched matcher

`SwitchedMatcher` matches two sets of `float` descriptors, one per row of a
`CV_32FC1` matrix, by L2 distance. A `MatcherSpec` says which matches to keep:
the `k` nearest candidates of each query, and of those the ones no farther than
`radius` (0 sets no maximum). Optional masks leave queries and candidates out.
The result, a `MatchGraph`, is the `Graph` that `FmBruteForce<float,
FdMat<float>>` of [`lib_lfd`](../lfd/README.md) fills, and on the CPU it is that
matcher that runs.

```cpp
lsfm::MatcherSpec spec;
spec.k = 2;
lsfm::SwitchedMatcher matcher(spec);
const lsfm::MatchGraph& graph = matcher.match(queries, candidates);
// graph.distances[graph.relations[q] .. graph.relations[q + 1]) are the matches of query q.
```

Per call it asks `choose_backend` for the operation `match.l2.<size>`, `<size>`
being the number of values of a descriptor (such as `match.l2.72`). The size of
the work is the number of query and candidate pairs the masks include, so where
no calibration holds the operation, `min_pixels` and `LSFM_MIN_PIXELS` are read
as a number of pairs: with the default, `auto` takes the GPU from 76 800
pairs, such as 300 queries against 256 candidates. `backend()` and `choice()`
say where the last call ran and why.

A call with `k` = 0, which keeps every candidate, runs on the CPU in every mode:
the result is as large as the search, so copying and sorting it would dominate.
Where the device fails, running out of its memory included, the call runs on the
CPU and the reason starts with `the device failed`. The device cannot rank a
distance that is not a finite `float`, such as that of a descriptor holding a
NaN; where that leaves a query with fewer than `k` candidates, the call runs on
the CPU too and says so. A NaN in a candidate that enough others outrank goes
unnoticed, and has no defined place on the CPU either.

On a device, `cv::cuda::DescriptorMatcher` chooses the `k` candidates of each
query and the host computes their distances again with `FdMat<float>::distance`,
then orders them and applies `radius`. A pair's distance is therefore the CPU's;
only the choice among candidates at nearly equal distances can differ. Per query
the device gives as many matches as the CPU, at distances equal within a
relative 1e-4, and the same candidate where the neighboring distances differ by
more than that; a candidate within 1e-4 of `radius` may be kept on one side and
dropped on the other. That comparison is `DeviceMatchesCpu` in
`tests/test_switched_matcher.cpp`, which skips without a device and fails instead
where `LSFM_REQUIRE_CUDA_DEVICE=1` is set.

Both paths need memory that grows with the number of pairs. For `k` other than 2
the device holds one `float` per pair, queries times candidates, while it
selects. On the CPU, `FmBruteForce` holds 16 bytes per pair before it trims to
`k`.

## The switched LBD descriptor

`SwitchedLbd` computes the LBD descriptor of each of a set of line segments from
the two gradient images, both `CV_16SC1` or both `CV_32FC1`. An `LbdSpec` gives
the support region: `bands` (9) bands of `band_width` (7) pixel rows each. The
result is a `CV_32FC1` matrix with one row of `bands` times 8 values per line,
the layout `SwitchedMatcher` takes, and it holds what `FdcLBD` of
[`lib_lfd`](../lfd/README.md) gives for the same input.

```cpp
lsfm::SwitchedLbd lbd;
const cv::Mat& descriptors = lbd.describe(dx, dy, lines);  // std::vector<lsfm::LineSegment2f>
```

Per call it asks `choose_backend` for the operation `lbd.<bands>x<width>` (such
as `lbd.9x7`). The size of the work is the number of pixels the descriptors
sample: over the lines, the length in whole pixels times `bands` times
`band_width`. Where no calibration holds the operation, `min_pixels` and
`LSFM_MIN_PIXELS` are read as a number of those; a line of 100 pixels has 6300
with the default bands. `backend()` and `choice()` say where the last call ran
and why.
A call whose lines are none or all shorter than a pixel runs on the CPU in every
mode. Where the device fails, running out of its memory included, the call runs
on the CPU and the reason starts with `the device failed`.

On a device, one thread sums the gradient over each row of a line's region and
one the rows of each band; the host downloads the band sums, 8 per band, and
makes the descriptors from them with the code `FdcLBD` runs. The sums are the
CPU's operation by operation, without a fused multiplication and addition, so
the descriptors are equal to the last bit, given a CPU build that fuses none
either: that is the default on x86-64, not one for a processor with FMA such as
`-march=native`. That comparison is `DeviceMatchesCpu` in
`tests/test_switched_lbd.cpp`, which skips without a device and fails instead
where `LSFM_REQUIRE_CUDA_DEVICE=1` is set. The gradient images are uploaded with
every call. The object keeps the device memory it used, so a loop over frames
allocates only until its blocks have grown to the largest image and number of
lines.

The reference `describe` returns shows the last call's result; a `cv::Mat` copied
from it keeps its own. A line shorter than a pixel, or one over a region without
a gradient, gets a row of zeros, as `FdcLBD` gives it; leave such
rows out of a match with the matcher's masks. A line that is not finite is
refused with `std::invalid_argument`, and so is one whose region reaches beyond
2^24 pixels from the origin: the center's coordinate plus half the length plus
half the region's height, in x or in y. A normal longer than one, which a
`LineSegment` accepts, stretches both halves by its larger component.

## The switched left-right descriptor

`SwitchedLrDescriptor` computes the descriptor the stereo and motion line matchers
of [`lib_lfd`](../lfd/README.md) use: from the two gradient images and the image,
`CV_16SC1` twice and `CV_8UC1`, or `CV_32FC1` three times. The result is a
`CV_32FC1` matrix with one row of 40 values per line, and it holds what
`FdcGenericLR` with `GchGradImgInterpolate` gives for the same input.

```cpp
lsfm::SwitchedLrDescriptor lr;
const cv::Mat& descriptors = lr.describe(gx, gy, img, lines);  // std::vector<lsfm::LineSegment2f>
```

An `LrSpec` says where it samples, with the arguments of `FdcGenericLR`: `pos`
(-1), the offset of the left side's first row from the line, `step_dir` (1), the
direction to its second row two pixels further, and `lstep` (1), the step along
the line. The right side negates the first two.

Per call it asks `choose_backend` for the operation `lr.grad_img`. The size of
the work is the number of positions the descriptors sample,
`lr_sampled_positions` over the lines: a line of 100 pixels has 400. Unlike in
the LBD descriptor a line shorter than a pixel counts as one pixel long; a line
whose length in whole pixels is below `lstep` gets a row that is not a number. A
call without a line, or with an `lstep` above every line's length in whole
pixels, runs on the CPU in every mode. The fallback of a failing device, the
kept device memory and the result's reference are those of `SwitchedLbd` above,
and so are the lines it refuses, with the rows' offset in place of the region's
height; an `lstep` that gives a row more than 2^24 positions is refused too.

On a device one thread sums each of a line's four rows, and the host makes the
values from the sums with the code `GchGradImgInterpolate` runs, so the
descriptors are equal to the last bit under the condition stated for the LBD
descriptor. That comparison is `DeviceMatchesCpu` in
`tests/test_switched_lr_descriptor.cpp`.

`FdcGenericLR`'s distance of two descriptors is the product of the distances of
their halves. `SwitchedMatcher` compares whole rows, so its matches of these
descriptors are not those of `FmBruteForce` with that distance. The
[switched line matchers](#the-switched-line-matchers) compute that distance.

## The switched line filters

`SwitchedStereoLineFilter` and `SwitchedMotionLineFilter` choose which pairs of
lines a matcher compares. They give the pairs `create` of `StereoLineFilter` and
of `MotionLineFilter` in [`lib_lfd`](../lfd/README.md) gives, called with match
counts, as a list sorted by the first and then by the second line.
`FmBruteForce::trainMatches` takes the list and computes the distances:

```cpp
lsfm::StereoFilterSpec spec;
spec.height = image.rows;
lsfm::SwitchedStereoLineFilter filter(spec);
const lsfm::LinePairs& pairs = filter.candidates(left, right);  // std::vector<lsfm::LineSegment2f>
matcher.trainMatches(left_descriptors, right_descriptors, pairs);
```

A `StereoFilterSpec` holds the arguments of `StereoLineFilter`: the image height,
the largest disparity (10000), the largest difference of the directions (45
degrees) and the overlap in y (0.5). A `MotionFilterSpec` holds the image size,
the largest difference of the directions (5 degrees) and the largest distance (200
pixels, 0 for no limit): a pair is left out when its start points and its end points
are both farther apart. `candidates` also takes the movement of the image from the
previous frame to the new one, and the distance is measured after it.

Per call they ask `choose_backend` for the operation `filter.stereo` or
`filter.motion`. The size of the work is the number of pairs, the product of the
two line counts. A call without a pair runs on the CPU in every mode. The fallback
of a failing device, the kept device memory and the result's reference are those
of `SwitchedLbd` above.

The CPU filter skips most pairs by its bins, so the GPU wins later than elsewhere:
on a GTX 1060 from about 250 lines per side for the motion and from 500 for the
stereo filter ([results](../../evaluation/performance/README.md#oxygen-the-line-filters)).
Without a calibration and with the default `min_pixels`, `auto` uses these
thresholds of the filters' own.

On a device one thread tests a first line with 64 second ones and writes a bit for
each, so a few lines already give the card thousands of threads. The host reads the
pairs from the bits, on the threads OpenCV has, and writes them over those of the call
before, so the object keeps the memory of its largest result. The test compares and subtracts what the host took from the lines, and rounds a distance as the CPU
does, so its list is the CPU's, pair for
pair, under the condition stated for the LBD descriptor: a CPU build that fuses no
multiplication and addition. `tests/test_line_pairs.cpp` compares the test on the
host, and the `DeviceMatchesCpu` cases of `tests/test_switched_line_filter.cpp` do
on a device.

A line that is not finite, or that reaches beyond 2^24 pixels from the origin, is
refused with `std::invalid_argument`, which names the line; remove it before the call.
In the motion filter this holds for a line of the previous frame after the movement as
well. A line may leave the image: as in `MotionLineFilter`, one that lies more than a
cell of the grid, 1/12 of the image size, outside it has no pair.

## The switched line matchers

`SwitchedStereoLineMatcher` and `SwitchedMotionLineMatcher` do all that
`StereoLineMatcher` and `MotionLineMatcher` of [`lib_lfd`](../lfd/README.md) do for
the lines of two images: choose the candidate pairs, describe their lines, compare
the descriptors, and keep a pair whose lines are each other's nearest:

```cpp
lsfm::StereoMatcherSpec spec;
spec.filter.height = left_img.rows;
lsfm::SwitchedStereoLineMatcher matcher(spec);
const lsfm::LineMatches& matches =
    matcher.match({left_gx, left_gy, left_img}, left_lines, {right_gx, right_gy, right_img}, right_lines);
```

A spec holds that of the filter, with the matcher's defaults (a largest difference of
the directions of 5 degrees for both, a largest distance of 1000 pixels for motion),
and the `LrSpec` of the descriptors. The stereo spec's `max_distance` is the largest
distance of two descriptors that match, 0 for no limit. The motion matcher takes the
mean distance of the previous lines from their nearest candidates as that limit, and
`match` also takes the movement. `match_descriptors` takes the descriptors of
`SwitchedLrDescriptor` in place of the images, for example those of the previous
frame.

The matches are sorted by the first line, and `distance` is that of the descriptors:
the product of the distances of their halves. Of candidates at the same distance the
one with the smallest index is the nearest, and a pair whose distance is not a number
is left out; `StereoLineMatcher` and `MotionLineMatcher` leave both open. They also
take their distances from OpenCV, which adds up the squares in an order that depends
on the processor, so the last bits of a distance can differ from theirs. The options
`k` and radius of their brute-force matcher are not part of the spec.

Per call they ask `choose_backend` for the operation `match.stereo` or `match.motion`,
with the number of line pairs as the size of the work, as the filters do, whether the
descriptors are given or not. The upload
of the images is most of the GPU's time for a few lines, and the policy does not see
their size. A call without a pair runs on the CPU in every mode. The fallback of a
failing device, the kept device memory and the result's reference are those of
`SwitchedLbd` above, and the refused lines and images those of the filter and of the
descriptor.

On a device the four stages leave everything there but the result:

1. The filter's test appends the kept pairs to a list. The list has room for one pair
   in 16, at most 8 million, and is written again where there are more.
2. The descriptors are made from the images, or uploaded where they are given.
   Without a kept pair this stage is left out.
3. One thread per kept pair computes the distance and offers the pair to both of its
   lines as an atomic minimum of the distance's bits, followed by the index of the
   other line. A pair's place in the list therefore does not matter.
4. The host downloads the nearest candidate of each line and keeps the pairs that name
   each other, with the code the CPU path uses.

The matches and their distances equal the CPU path's to the last bit, under the
condition stated for the LBD descriptor. The `DevicePath` cases of
`tests/test_switched_line_matcher.cpp` hold the device to the CPU, and its `CpuPath`
cases the CPU to `StereoLineMatcher` and `MotionLineMatcher`.

## Benchmark

```bash
bazel run -c opt --//tools/bazel/features:cuda=true //libs/gpu:bench_matcher
```

`bench_matcher` times `SwitchedMatcher` in mode `cpu`, `cuda` and `auto`, `auto`
with the default `BackendPolicy`, on 1000, 4000 and 10000 query and as many
candidate descriptors of 72 values with `k` = 2. Each row's label names the
backend that ran, and `pairs_per_second` counts the descriptor pairs compared.
On a machine without a usable CUDA device the `cuda` rows are skipped with an
error message, and the `auto` rows show `cpu`. The CPU matcher takes 1.6 GB for
10000 against 10000; `-- --benchmark_filter=/1000/` runs the smallest rows
alone. Measured times are in the
[performance README](../../evaluation/performance/README.md#oxygen-descriptor-matching).

`bench_lbd` times `SwitchedLbd` in the same three modes on 1000, 4000 and 10000
lines of 20 to 180 pixels in `short` gradient images of 1920x1080 pixels;
`lines_per_second` counts the lines described. `bench_lr_descriptor` does the same
for `SwitchedLrDescriptor`, with a `uchar` image of that size.

`bench_line_filter` times both line filters with their default settings in the
three modes on 300 to 10000 lines per side, drawn the same way;
`pairs_per_second` counts the pairs tested and `kept` those in the result.
`bench_line_matcher` times both line matchers from the images in the three modes, and
`StereoLineMatcher` and `MotionLineMatcher` beside them, on 100 to 10000 lines per
side whose second set is the first one moved by 8 pixels; `matches` counts the result.
`BM_StereoGiven` gets the descriptors instead of the images.

`bench_lsd_chains` times `LsdChains` in the same three modes and `LsdCC` on drawn
images of 640x480, 1920x1080 and 3840x2160 pixels; `segments` counts the segments
found. `LsdCC` runs on one thread, the CPU form of `LsdChains` on all of OpenCV's.

`bench_line_stream` times `LineStream` beside `LsdChains` in mode `cpu` and `cuda` on
moving frames of 1920x1080 and 3840x2160 pixels: `BM_OneByOne` is the time from a
frame to its segments, `BM_Full` the time between two results while a second frame
is always in the stream. `BM_Described` is `BM_OneByOne` with the LBD descriptors.

## Measuring the crossover

```bash
bazel run -c opt --//tools/bazel/features:cuda=true //libs/gpu:lsfm_gpu_calibrate -- \
    --device 0 --repetitions 9 --sizes 640x480,1920x1080,3840x2160 --counts 250,1000,4000
```

Measure with `-c opt`, as the programs that use the file are built: without it
the CPU paths are far slower and the crossover comes out too low.

At each size it times the CPU path and the GPU path of the gradients Sobel 3 and
7, Scharr and Gaussian 7, of the edge sources (`edges.sobel.3`, `edges.scharr.3`,
`edges.sobel.3.laplace.3`), and of the quadrature filter, `pc_lgf` and `pc_sqf`
with their default parameters (`frequency.quadrature_lgf.1`,
`frequency.pc_lgf.4`, `frequency.pc_sqf.4`), and of the line chain detector
(`lsd.chains`). It times the matcher and the line descriptors at each number of
descriptors, and the line filters and the line matchers at as many lines per side. It prints the
crossover it finds for
each and writes one `Calibration` that holds them all to `--out`, by default the
file the policy reads. Every run measures everything and replaces the file, so a
sweep of one's own needs both `--sizes` and `--counts`.

A timed pass is what a caller with a host image pays: the upload, the computation
and the download of every result. For a gradient these are `gx`, `gy`, the
magnitude and the direction; for a frequency operator the even response, both odd
components and their magnitude, the direction, the energy, the phase and, for
phase congruency, the phase congruency itself. For an edge source they are what a
line detector needs: the direction map, the seeds and the squared magnitude; its
derivatives stay on the device. Not timed is what `LsdHoughP` and `LsdHough` do on
top: both link the edges on the device, and `LsdHough` also reads the derivatives and
the direction, through `LsdLd`. The CPU pass computes the same results. The time is the median of the repetitions after two warm-up passes,
which also build a frequency operator's filter bank and transform plans, so a
program pays for those once per image size on top. The first use of the GPU in a
process may also wait for the driver to compile the kernels, which a build for the
card's own architecture avoids. A caller that reads fewer
results downloads less, and its own crossover may differ.

Without `--sizes` it times nine sizes from 160x120 (0.02 MP) to 3840x2160, so a
card that wins from a few tens of thousands of pixels has its crossover inside
the sweep. When the GPU path cannot run an edge source, a frequency operator, the
matcher, a line descriptor, a line filter, a line matcher or the line chain detector at one size, for
example because the device runs out of memory for a filter bank at 3840x2160, the
command reports the reason, writes the other operations, and exits with 1; `--sizes`
and `--counts` limit the sweep. A
crossover also applies above the largest size measured: in mode `auto` an image
too large for the card is tried on the GPU, runs out of memory and is then
computed on the CPU, every time. Use mode `cpu` for such images.

Every image operation runs on noise. For an edge source the content matters, since the
CPU takes longer to suppress a pixel on an edge than on a flat area. With the default
thresholds the Sobel source finds edge pixels on about 37 % of the noise and on 31 to
36 % of the first five test photos of BSDS500, on which the CPU needs 70 to 95 % of the
time per pixel. For the Laplace source these are 47 %, 20 to 37 %, and 79 to 100 %. On an
image with large flat areas the GPU gains less than the calibration says. The
operation's name says neither the thresholds nor whether the
suppression knows 4 or 8 directions, and both are timed with the defaults.

For matching it times `SwitchedMatcher` with `k` = 2 on random descriptors of
unit length with 72 values, the size of an LBD descriptor, as many queries as
candidates, copies included, and writes the operation `match.l2.72`. Its sizes
are descriptor pairs: a count of 1000 is a size of 1 000 000. `--counts` takes
counts from 1 to 20000; without it they are 50, 100, 250, 500, 1000, 2000 and
4000, the last of which is 16 million pairs and takes 256 MB in the CPU
matcher. For `k` other than 2 the device makes one pass per neighbor over all
pairs, so its time grows with `k` while the policy sees only the pairs, and a
crossover measured at `k` = 2 is optimistic for a large `k`.

For the LBD descriptor it times `SwitchedLbd` with 9 bands of 7 rows on as many
random lines as the count says, of 20 to 180 pixels, in `short` gradient images
of 1920x1080 pixels, copies included, and writes the operation `lbd.9x7`. Its
sizes are sampled pixels: 1000 lines of 100 pixels are 6 300 000. The upload of
the two images is most of the GPU's time for a few lines and grows with the
image, which the policy does not see, so a crossover measured at 1920x1080 is
too high for smaller images, and too low for larger ones and for `float`
gradients, which are twice the size.

For the left-right descriptor it times `SwitchedLrDescriptor` with the default
`LrSpec` on the same lines and gradients and a `uchar` image, and writes the
operation `lr.grad_img`. Its sizes are sampled positions: 1000 lines of 100
pixels are 400 000. As for the LBD descriptor, a crossover measured at
1920x1080 is too high for smaller images and too low for larger ones, and also
too low for `float` images: the three take 12 bytes per pixel, not 5.

For the line filters it times `SwitchedStereoLineFilter` and
`SwitchedMotionLineFilter` with their default settings on two sets of such lines
in an image of 1920x1080 pixels, without a movement, and writes the operations
`filter.stereo` and `filter.motion`. Their sizes are line pairs: a count of 1000
is a size of 1 000 000. The device tests every pair, and the CPU only those that
share a bin, so the crossover moves with how the lines lie: lines spread over
fewer bins cost the CPU more.

For the line matchers it times `SwitchedStereoLineMatcher` and
`SwitchedMotionLineMatcher` with their default settings on as many such lines and the
same ones moved by 8 pixels, so that every line has a partner, from two `short`
gradients and a `uchar` image per side, and writes the operations `match.stereo` and
`match.motion`, whose sizes are line pairs as well. The CPU path describes only lines
with a candidate, so views with few lines in common cost it less. As for the
descriptors, a crossover measured at 1920x1080 is too high for smaller images. It is
too low for `match_descriptors`: given descriptors save the CPU most of its time and
the GPU less. Give a matcher that is used this way a larger `min_pixels`.

For the line chain detector it times `LsdChains` with its default settings on an
image of random strokes, one per 4000 pixels, under noise of up to 8 gray levels.
Its time depends on the content: on noise alone it would find far more edges than in
any camera image, and without noise the CPU form takes less than a third of the time
at 1920x1080. The CPU form runs on all of OpenCV's threads, so the crossover depends
on their number.

On a machine without a usable CUDA device it prints so and writes nothing.

## Device memory

A stage that keeps its data on a device takes a `std::pmr::memory_resource`.
`DeviceMemoryPool` is one over another: a request takes the smallest free block
that holds it, and where none does, the pool returns its largest free block
upstream before it allocates, so it holds no more blocks than were in use at the
same time. A stage that asks for the same sizes on every frame therefore stops
allocating once the blocks have grown to its needs, given that it asks for one
alignment. The pool never touches the
memory it manages, and belongs to one thread and to users of one stream.

`cuda_memory(device)` is the resource of a CUDA device's memory (`cudaMalloc`
and `cudaFree`), one per device for the life of the process; destroy a pool over
it before `main` returns. An index that names no device throws
`std::out_of_range`, which on a machine without a device and in a build without
CUDA is every index.

## Compaction

`device_nonzero_indices(mask, memory, device)` uploads a `CV_8UC1` mask, lists
its nonzero pixels on the device and downloads only that list: the indices
`row * cols + col` in ascending order, so row by row. `memory` is device memory
of that device, such as a `DeviceMemoryPool` over `cuda_memory(device)`, which
then serves repeated calls of one size without new device allocations. Without
a device, and in a build without CUDA, a mask with pixels throws
`std::out_of_range`; unlike a stage, it has no CPU path.

## Kernels

The package compiles its own `.cu` files, `src/**/*.cu`, into `gpu_kernels` with
`project_cuda_library` ([CUDA](../../docs/BAZEL.md#cuda)); `lib_gpu` links it
in a CUDA build only. Only `.cu` files and the `.cuh` headers they share include
CUDA headers.

## Python

`le_gpu` exposes the same switch, the gradient, the edge sources, the frequency
operators, the line descriptors, the line filters, the line matchers, the matcher, the
line chain detector and the calibration ([bindings](python/README.md)), and is part of the `lsfm` wheel, where the GPU is
available only in [the CUDA wheel](../../docs/BAZEL.md#the-cuda-wheel).

The specification is
[the gpu-backend-policy spec](../../openspec/specs/gpu-backend-policy/spec.md).
