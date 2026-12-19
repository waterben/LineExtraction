# GPU Library

The runtime switch between the CPU and CUDA. The library decides, for each piece
of work, whether it runs on the CPU or on the GPU, from a policy a program or
its environment sets and, where a calibration exists, from what was measured on
the machine. It contains no GPU code itself: the stages that have a CUDA path
(the GPU gradient is the first) ask `choose_backend` which one to take.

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
| **OnceWarner** | `gpu/once_warner.hpp` | Prints each warning once, so a loop over frames reports a fallback once |

All code resides in the `lsfm` namespace.

## The choice

`choose_backend(policy, work, context)` takes the policy, the work (its
operation name, its pixel count and whether its input is already on the GPU)
and what the machine offers:

| Mode | Choice |
|---|---|
| `cpu` | Always the CPU |
| `cuda` | CUDA when a device is usable, else the CPU |
| `auto` | The CPU without a usable device; CUDA for an input already on the GPU; otherwise CUDA exactly when the pixel count reaches `min_pixels` |

`kDefaultMinPixels` is 4 000 000 pixels. With the copy to the GPU counted, the
GPU benchmark found the 3x3 convolution and the Sobel gradient faster on all
CPU cores at 1920x1080 on both measured cards and tied at 3840x2160
([results](../../evaluation/performance/README.md#measured-results)); the
default lies between the two.

### The threshold of auto

For an input on the CPU, `auto` takes the threshold of the operation from the
calibration when it has one, and `min_pixels` otherwise. A calibration holds,
per operation name such as `gradient.sobel.3`, timed samples (pixels, CPU
milliseconds, GPU milliseconds with the copies) and the crossover in them: the
smallest sampled size from which the GPU needs at most 95 % of the CPU time at
that size and at every larger one, or `never` where it does not win at the
largest. `Calibration::save` and `Calibration::load` write and read it as JSON; a file whose stored crossover is not the one its samples give, or whose samples are empty or repeat a size, is refused.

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

## Python

`le_gpu` exposes the same switch ([bindings](python/README.md)), and is part of
the `lsfm` wheel, where the GPU is never available unless the wheel was built
with CUDA.

The specification is
[the gpu-backend-policy spec](../../openspec/specs/gpu-backend-policy/spec.md).
