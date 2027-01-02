---
question: What does a detection save when it leaves its results on the device?
answer: On the ZBook's RTX A3000 it saves the final copy, 0.13 ms of a 2.46 ms detection at 1920x1080 and 0.38 ms of 7.56 ms at 3840x2160. Copying the segments to the host afterwards takes longer than a plain detection, by 0.24 ms and 0.58 ms.
measured: 2027-01-02
machine: ZBook, i7-11850H (8 cores, 16 threads), RTX A3000 Laptop 6 GB, CUDA 13.0.88, --config=release, mains power
data: Synthetic 1920x1080 and 3840x2160 frames, random strokes under a little noise
program: evaluation/performance/tools/measure_device_input.cpp
---
# Results that Stay on the Device

`LsdChains::detectToDevice` [leaves what it finds in device memory](../../libs/gpu/README.md#results-that-stay-on-the-device):
gradient, edge map, points, chains and segments. The host gets them only when it asks.
Compared here is a detection of the same image, already on the device, in three ways:
`detect`, which ends with the segments in host memory, `detectToDevice` alone, and
`detectToDevice` followed by `lineSegments()` on the handle. The segments are the same,
2478 at 1920x1080 and 10207 at 3840x2160, and `libs/gpu/tests/test_device_lines.cpp`
holds the handle's results to those of `detect`.

The figures are the middle one of three runs of `measure_device_input`, each the median
of 200 calls. The card's memory clock was 5501 MHz under load.

## Results

One call with the image on the device, ms:

| Frame | `detect` | `detectToDevice` | `detectToDevice`, then the segments on the host |
|---|---|---|---|
| 1920x1080 | 2.46 | 2.33 | 2.70 |
| 3840x2160 | 7.56 | 7.18 | 8.14 |

## Reading

- What stays on the device saves the copy at the end, about a twentieth of a detection.
- Reading the segments from the handle costs more than `detect`. A caller who needs
  them on the host should call `detect`; `detectToDevice` is for work that goes on
  on the device.
- No stage reads a handle on the device yet, so these figures say nothing about what a
  longer pipeline saves.
- The frames here are synthetic. The figures say what the transfers cost, not how long a
  photo takes.

## How to reproduce

```bash
flags="--config=release --//tools/bazel/features:cuda=true"
# For CUDA 13 on an Ampere card:
flags="$flags --@opencv//:cuda_arch=86 --@@rules_cuda+//cuda:archs=sm_86"
bazel test $flags --test_env=LSFM_REQUIRE_CUDA_DEVICE=1 //libs/gpu:all
bazel run $flags //evaluation/performance:measure_device_input
```
