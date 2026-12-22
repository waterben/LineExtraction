# Proposal

## Why

`LsdChains` finds the segments of a 1920x1080 image in 8.5 ms on a GTX 1060, but
it takes one image at a time: the caller waits for the upload and for the
detection, and the device idles while the next frame is fetched. A program that
follows a camera at 30 frames per second needs its own thread for that, pinned
memory for a fast upload, and the time from a frame to its segments, frame after
frame. Nobody has measured that time at a camera's pace either: every number so
far comes from detecting in a tight loop, where the device never clocks down.

## What Changes

- `lsfm::LineStream<FT>` (header `gpu/line_stream.hpp`, in `lib_gpu`) detects
  the line segments of frames in the background, in their order. `push` copies a
  frame into a buffer of the stream, starts its upload and returns; one worker
  thread detects; `pop` waits for the oldest frame and gives its segments, the
  backend that ran and the time from `push` to the segments.
- The stream has a fixed number of frames in flight, two by default. When all are
  taken `push` returns false and takes nothing, so the caller chooses between
  waiting for a result and dropping the frame.
- The upload of a frame runs beside the detection of the frame before it, from
  pinned memory and on a device stream of its own. The buffers belong to the
  stream and are kept while the frame size stays the same.
- The backend is chosen per frame as `LsdChains` does, under the same operation
  `lsd.chains`, and a frame gives the segments `LsdChains` finds in it. Without a
  device the frames are detected on the CPU, also in the background.
- `le_gpu.LineStream` is the Python binding.
- A Google Benchmark target times the stream beside `LsdChains`, and
  `//evaluation/performance:measure_line_stream` plays frames at a camera's rate
  and prints the distribution of the time from frame to segments and the frames
  that found no free buffer.

Non-goals:

- No image or segment on the device in the public interface, and no descriptor or
  matching in the stream; the backlog holds the segments a descriptor would read
  there.
- No second detection at the same time: one worker, one device.
- No capture, no video decoding, no dropping of frames by the stream itself.

## Capabilities

### New Capabilities

- `gpu-line-stream`: the detection of frames in the background, its order, its
  bound, its equality with `LsdChains`, its errors and its Python binding.

### Modified Capabilities

None.

## Impact

- Code: `libs/gpu` (`include/gpu/line_stream.hpp`,
  `include/gpu/detail/chain_stream.hpp`, `src/chain_stream.cpp`,
  `include/gpu/detail/device_frame.hpp`, `src/device_frame_buffers.hpp`,
  `src/device_frame.cpp`,
  `include/gpu/detail/chain_switch.hpp`, `src/chain_switch.cpp`,
  `include/gpu/detail/device_line_chains.hpp`, `src/line_chains_cuda.cpp`,
  `src/device_derivatives.hpp`, `src/device_derivatives.cpp`, tests, a benchmark,
  `BUILD.bazel`), `libs/gpu/python`, `evaluation/performance`.
- Dependencies: none added.
- Documents made stale: `libs/gpu/README.md`, `libs/gpu/python/README.md`,
  `README.md` (module table), `docs/BAZEL.md` (benchmark table),
  `docs/internal/backlog.md`, `evaluation/performance/README.md`.
  Lister terms: `--path libs/gpu --term LsdChains --term bench_lsd_chains`.
- CI: `.github/workflows/cuda.yml` compiles the GPU path; the device cases skip
  without a device and run on the owner's GPU machines.

## Sequence

It stands on `LsdChains`, whose branch it is stacked on. Descriptors that read the
segments on the device come after it.

## Decisions

- A worker thread, not a split of the detection into a start and a fetch: the
  kernels read about twenty counters back while they run, so a thread has to wait
  for them in any case.
- The detection stays on the device's default stream and only the upload gets a
  stream of its own, made not to wait for the default one. Everything the
  detector calls, OpenCV's filters and Thrust included, uses the default stream
  today, and one worker needs no second.
- The stream is a class beside `LsdChains`, not an `LsdBase`: that interface
  promises the lines of the image passed in when `detect` returns.
- A frame is copied, so that the caller may reuse its memory once `push` returns.
  A region of a larger image is taken as an image of its own.
- The settings are a plain struct given once. A stream whose settings change
  between frames would need them stored per frame, which no caller asked for.
- Profile balanced: a thread and device copies over a detector that exists.
