# Review

## 2026-12-22 -- task review -- 30fbfc9

Fresh-context review of the whole change (one scope), read-only.

- fixed, high: with the derivative's limit raised to 2^24, a Sobel of 7 taps ran on the device, where two derivatives saturated at -32768 overflow the squared magnitude and the histogram indexes below its first bin. The limit is 32 767 now, with a test.
- fixed, medium: the quotients' precision was read from `ZeroCrossing`, not from its `FastZC`. The trait takes it from the latter; a device case mixes the two.
- fixed, low: no device case with a wider gradient; two comments of `edge_stage.hpp` on the seeds' order and the Laplacian; OpenCV's DFT limit without SSE3, which the device path now follows.
- checked and right: the crossings, their settling, the seeds and the linking mask against the CPU code; borders; state between images; the suppression path.
