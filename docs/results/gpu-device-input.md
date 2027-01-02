---
question: What do an image that is on the device already, and a CUDA stream of one's own, save?
answer: On the ZBook's RTX A3000 an image on the device saves 0.3 ms of a 2.7 ms detection at 1920x1080 and 0.8 ms of 8.4 ms at 3840x2160. Two detectors on streams of their own do 1.3 times as much at 1920x1080 as on the default stream, and 1.07 times at 3840x2160.
measured: 2027-01-02
machine: ZBook, i7-11850H (8 cores, 16 threads), RTX A3000 Laptop 6 GB, driver 580.196.07, CUDA 13.0.88, --config=release, powersave CPU governor, mains power
data: Synthetic 1920x1080 and 3840x2160 frames, random strokes under a little noise
program: evaluation/performance/tools/measure_device_input.cpp
---
# Images on the Device and Streams

`LsdChains`, `LineStream`, the switched gradient and the switched frequency-domain
operators take [an image that is on the device already](../../libs/gpu/README.md#images-on-the-device-and-streams),
and a CUDA stream of the caller's. Compared here is the same work on the same pixels:
from host memory, which was the only way before, from device memory on the default
stream, and from device memory on a stream of its own. The segments are the same in all
three, 2478 at 1920x1080 and 10207 at 3840x2160, and
`libs/gpu/tests/test_device_input.cpp` holds them to that.

The figures are the middle one of three runs of `measure_device_input`, each the median
of 200 calls. The card's memory clock was 5501 MHz under load.

## Results

### One call, ms

| Work | Frame | Image in host memory | Image on the device | On the device, own stream |
|---|---|---|---|---|
| `LsdChains` | 1920x1080 | 2.72 | 2.45 | 2.44 |
| `LsdChains` | 3840x2160 | 8.41 | 7.62 | 7.62 |
| Gradient and its magnitude | 1920x1080 | 2.02 | 1.82 | 1.78 |
| Gradient and its magnitude | 3840x2160 | 7.92 | 7.10 | 7.10 |

The gradient's magnitude is downloaded in all three, so only the upload is saved.

### Two detectors at once

200 detections of an image on the device by each detector, on two threads, ms of wall
time. The first column is one detector alone doing 200.

| Frame | One detector | Two, default stream | Two, own streams | Gain of own streams |
|---|---|---|---|---|
| 1920x1080 | 497 | 961 | 747 | 1.29x |
| 3840x2160 | 1532 | 2946 | 2753 | 1.07x |

### The video stream

`LineStream` now runs its detection on a stream of its own. `measure_line_stream`, LBD
descriptors 9x7, 30 frames per second, 600 frames, milliseconds from `push` to the
result, the middle one of three runs, on the commit before and on this code, in turns:

| Frame | Median before | Median now | 99th percentile before | 99th percentile now | Call of `push` before | now |
|---|---|---|---|---|---|---|
| 1920x1080 | 4.30 | 4.25 | 5.29 | 5.33 | 0.40 | 0.39 |
| 3840x2160 | 12.48 | 12.41 | 13.95 | 14.21 | 0.89 | 0.83 |

No frame was dropped, and the segments per frame are the same, 2571 and 10260.

## Reading

- What an image on the device saves is the upload, about a tenth of a detection and of a
  gradient with its download.
- A stream of its own does not make one call faster. It lets another's work run beside
  it. How much that gives depends on how busy one detector keeps the card. At 1920x1080
  two detectors gain a third, at 3840x2160 little, likely because one detection there
  leaves the card little idle time.
- With the default stream two detectors take about as long as one doing both, so they
  take turns.
- `LineStream` is as fast as before. The differences are within what three runs of the
  same code spread.
- The frames here are synthetic. The figures say what the transfers cost, not how long a
  photo takes.

## How to reproduce

```bash
flags="--config=release --//tools/bazel/features:cuda=true"
# For CUDA 13 on an Ampere card:
flags="$flags --@opencv//:cuda_arch=86 --@@rules_cuda+//cuda:archs=sm_86"
bazel test $flags --test_env=LSFM_REQUIRE_CUDA_DEVICE=1 //libs/gpu:all
bazel run $flags //evaluation/performance:measure_device_input
bazel run $flags //evaluation/performance:measure_line_stream -- --mode cuda --fps 30 --frames 600 --size 1920x1080 --descriptors 9x7
bazel run $flags //evaluation/performance:measure_line_stream -- --mode cuda --fps 30 --frames 600 --size 3840x2160 --descriptors 9x7
```
