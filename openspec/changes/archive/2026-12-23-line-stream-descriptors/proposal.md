# Proposal

## Why

A program that follows lines from frame to frame needs a descriptor per segment.
Today it takes the segments from `LineStream` and hands them to `SwitchedLbd`
together with the image's gradient, which it has to compute again on the CPU and
upload, although the detection has just computed the same gradient on the device
and the segments are still there. Detection may take 20 of the 33 ms between two
frames, so descriptors and matching share the other 13.

## What Changes

- `LineStreamSettings` gains `descriptors`, an optional `LbdSpec`. With it a frame's
  result also holds the LBD descriptor of each of its segments, one row per
  segment. Without it nothing changes, and nothing more is computed.
- A frame detected on a CUDA device is described there, from the segments and the
  gradient the detection left in device memory: neither is uploaded or downloaded for
  it. Only the sums of the bands come back, from which the host makes the
  descriptors as `SwitchedLbd` does.
- A frame detected on the CPU is described by a `SwitchedLbd` with the stream's policy,
  from the gradient the detection computed.
- The descriptors are those `SwitchedLbd` gives for the frame's segments and the Sobel
  gradient of the frame, to the last bit, on both paths.
- `le_gpu.LineStream` takes `descriptors=(bands, band_width)`, and its results have
  the array.
- `bench_line_stream` and `measure_line_stream` time the stream with descriptors.

Non-goals:

- No matching in the stream, and no descriptor that stays on the device for a matcher.
- No other descriptor than LBD, and none in `LsdChains`.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `gpu-line-stream`: a frame's result can hold the descriptors of its segments.

## Impact

- Code: `libs/gpu` (`line_stream.hpp`, `detail/chain_stream.hpp`,
  `detail/line_chains.hpp`, `detail/device_line_chains.hpp`, `chain_stream.cpp`,
  `line_chains.cpp`, `line_chains_cuda.cpp`, `lbd.cpp`, `lbd_kernel.*`, tests, the
  benchmark), `libs/gpu/python`, `evaluation/performance`.
- Dependencies: none added.
- Documents made stale: `libs/gpu/README.md`, `libs/gpu/python/README.md`,
  `evaluation/performance/README.md`, `docs/internal/backlog.md`.
  Lister terms: `--path libs/gpu --term LineStream --term SwitchedLbd`.
- CI: `.github/workflows/cuda.yml` compiles the GPU path; the device cases skip
  without a device and run on the owner's GPU machine.

## Sequence

It stands on `LineStream` and `SwitchedLbd`. Matching the descriptors of two frames is
a change of its own.

## Decisions

- The device describes after the detection's download, in a second call on the same
  worker thread, rather than in one pass with one download. The download gives the
  number of pixels of each segment, which bounds how much one launch samples, and the
  extra wait is one more beside about twenty.
- A line's region is computed on the device from the fitted segment, with operations
  that are never fused, so that it equals the region the host computes for the
  `LineSegment` the caller gets.
- The descriptors are an option of `LineStream`, not a second stream: a program that
  wants them wants the segments of the same frame, and one worker keeps the order.
- Profile balanced: it joins two stages that exist.
