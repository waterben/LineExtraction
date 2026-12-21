# Review

## 2026-12-21 -- fresh-context reviewer (task loop) -- 09773b5.. -- WP-002 Ordered index compaction

Two `fix` findings, both fixed with the work package; none needs a person.

- `fix`, medium: the kernel promises to read a mask with a row pitch, but its
  only caller uploaded the mask densely, so no device case ran that arithmetic.
  The upload now aligns the device's rows to 64 bytes; the 101-column, one-column
  and 4099-column cases then read past a padding.
- `fix`, low: two structs of the kernel file had members without a default
  initializer. They have one now.

Unproven by reading: the kernel, the copies and the Windows compile, which need
the device run.

## 2026-12-21 -- fresh-context reviewer (task loop) -- 0cbb6da.. -- WP-001 Own kernels and device memory

No correctness, licensing or boundary defect. Four `fix` findings, all fixed
with the work package:

- `fix`, medium: the out-of-memory device case asked for twice the device's
  memory, which a Windows driver that falls back to host memory could serve. It
  asks for 2^50 bytes now.
- `fix`, low: header and README said a repeating stage allocates on its first
  frame only. With mixed sizes the pool can need a few frames until its blocks
  have grown. The text says so, and `StopsAllocatingWhenMixedSizesRepeat` holds
  the reviewer's sequence.
- `fix`, low: `evaluation/performance/README.md` gave the missing direct
  dependency on rules_cuda as the reason for the canonical flag name. Reworded.
- `fix`, low: nothing told a caller that the CUDA runtime does not promise to
  work after `main` returns. The header and the README do now.

Added with the fixes: the device cases fail instead of skipping where
`LSFM_REQUIRE_CUDA_DEVICE` is set.

Not confirmed by reading: that nvcc 12.6 takes `/Zc:preprocessor` on Windows.
