---
summary: Runs a stage of line extraction on the CPU or on a CUDA device, whichever is faster for the input.
code:
  - libs/gpu/include/gpu/backend.hpp
  - libs/gpu/include/gpu/calibration.hpp
  - libs/gpu/include/gpu/device_view.hpp
  - libs/gpu/include/gpu/device_lines.hpp
  - libs/gpu/include/gpu/lsd_chains.hpp
thesis: new
reports:
  - gpu-speed
  - gpu-device-input
  - gpu-device-lines
---
# The CPU or the GPU

## Idea

A GPU is faster than the CPU on large inputs and slower on small ones, where copying to
the device and back costs more than the work itself. So each stage with a CUDA path
decides for every input where it runs, from its size and from what was measured on the
machine.

## How it works

1. A `BackendPolicy` holds the mode (`auto`, `cpu` or `cuda`), a least size `min_pixels`
   and the device. A program sets it, or the environment does.
2. For a piece of work `choose_backend` takes the CPU or CUDA and gives the reason. With
   `auto` the GPU is taken from the threshold of the operation on. The size is counted in
   pixels, line pairs, descriptor pairs or sampled positions.
3. The threshold comes from a calibration file of the machine, written by
   `lsfm_gpu_calibrate`, or else from the library's default.
4. The switched stages are the gradient, the edge source, the frequency-domain
   operators, the two line descriptors, the descriptor matcher, the line filters, the
   line matchers and a whole line detector, `LsdChains`, which `LineStream` runs in the
   background for the frames of a video.
5. The gradient, the frequency-domain operators, `LsdChains` and `LineStream` also take
   an image that is on the device already, and a CUDA stream of the caller's to run on.
   Nothing is uploaded then, and detectors on streams of their own run beside each other.

[`libs/gpu`](../../libs/gpu/README.md) says how to use each of them.

## Limits

- CUDA only. Without it, and without a device, every choice is the CPU.
- `LsdChains` links edge pixels by local rules, so its segments are not those of
  `LsdCC`.
- The CPU and the GPU give equal results only in a build without fast-math, such as the
  default one and `--config=safe`. In a release build
  [they differ where a value lies on a limit](../results/gpu-speed.md#release-builds-differ).
- The default thresholds come from one or two graphics cards. A calibration measures
  those of another machine.

## Since the thesis

The thesis has no GPU code beyond its performance tests. The switch, the calibration and
the CUDA paths of the stages above are new.

## Sources

The stages follow the CPU classes of this repository that they switch.
