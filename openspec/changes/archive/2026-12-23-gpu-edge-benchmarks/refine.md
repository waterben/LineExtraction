# Refine

## 2026-12-22 -- architecture

Baseline: `calibrate.cpp` has one timer per kind of operation and a command that adds each operation separately; `gpuFrequency.cpp` holds a task that makes its operator per image and drops a time that fell back to the CPU; `support/parallel_bands.hpp` splits an image into one band per thread.

- `LsdEL`, `LsdEP` and `LsdHough` read the direction map, the seeds and the magnitude (`EsdLinking`, `EsdPattern`, `PixelEstimator`); `LsdHoughP` reads the linked binary map. Without the precise sub-pixel flag no segment detector reads the derivatives; `LsdHough` reads them and the direction through `LsdLd::imageData`, whose results it does not use.
- A band of rows passed as a region of the image takes its neighbors' pixels from the parent, so the derivatives at its edges are the whole image's; the suppression leaves out a border of its input, which the band's extra rows are.
- `le_edge`'s segment detectors read the magnitude as `float` without a check. Applied: the check, and detectors for `int`.
- The operation's name is made in `edge_stage.cpp` from a request; the calibration needs it without an image. Applied: the source's traits describe its filters separately.
- No new dependency, no new kernel, no change to a recorded contract: the calibration's file format stays.

## 2026-12-22 -- readiness

- Checks: every `Validate:` command runs here, the CUDA build without a device. The measurement and the device cases need the machine with a GTX 1060, which is available.
- Planned, not stumbled on: no toolchain, dependency, recorded contract or golden changes.
- Grants: none (workflow standard).
- Testing mode: test-after, D-005.

Verdict: ready: unattended
