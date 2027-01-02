# Decisions

## D-001 -- 2026-12-22 -- proposal -- accepted
What: the public interface takes `cv::Mat` frames; no header names `cv::cuda::GpuMat` or `cv::cuda::Stream`.
Why: should a caller hand in device images and streams itself? No header of `lib_gpu` names a CUDA type, so that a build without CUDA has the same interface, and no caller holds frames on the device yet. A decoder that leaves its frames there would be the reason to add it.
Reviewed: 2026-12-23 -- accept

## D-002 -- 2026-12-22 -- proposal -- accepted
What: when every buffer is taken, `push` returns false and drops nothing.
Why: what should happen when frames come faster than they are detected? Waiting would block a caller that pushes and pops on one thread for good, and dropping the oldest frame would hide the loss. The caller of a live camera drops the frame, the caller of a file pops first.
Reviewed: 2026-12-23 -- accept

## D-003 -- 2026-12-22 -- proposal -- accepted
What: `LineStream` has a Python binding in this change.
Why: is the binding needed now? Every other class of `lib_gpu` has one, and a script that reads a video is the quickest way to try the stream on real frames.
Reviewed: 2026-12-23 -- accept
