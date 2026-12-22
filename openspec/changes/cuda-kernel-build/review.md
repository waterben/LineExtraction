# Review

## 2026-12-22 -- openspec-verify -- 5f7d3c3 -- 2 CRITICAL, 2 WARNING, 3 SUGGESTION

Mode `first`, against `origin/cuda` (cb76126). All three tasks are ticked, no
spec deltas (`skip_specs`), no `decisions.md`, no `Deferred:` line. The fixes of
the two earlier reviews hold.

**CRITICAL**

- `openspec/specs/gpu-backend-policy/spec.md:79` requires every function of the
  package to behave in a build without CUDA as on a machine without a usable
  device. The new functions do not: `cuda_memory` returns null in one
  (`libs/gpu/src/device_memory_pool.cpp:82`) and throws `std::out_of_range` in
  the other (`libs/gpu/src/cuda_memory.cu:72`); `device_nonzero_indices` throws
  `std::runtime_error` (`libs/gpu/src/compaction.cpp:32`) against
  `std::out_of_range`, or an empty list for an empty mask. The proposal says
  both GPU specs stay accurate. Align the behavior, or narrow the requirement
  with a spec delta.
- `libs/gpu/include/gpu/device_memory_pool.hpp:76`: `docs-cpp`, a step of
  `check`, fails on five declarations without a comment: the four members of the
  private struct `Block` (lines 76 to 79) and the namespace `std::pmr`, which no
  header of `libs/` named before this branch. The recorded
  `tools.cpp.doc_comments` pass is another check.

**WARNING**

- `proposal.md`, Question: the RTX A3000 (CUDA 13) run it names has not
  happened. Only the `Not run:` notes in `tasks.md` say so, with no `Deferred:`
  line and no entry in `docs/internal/backlog.md`. Record it where it survives
  the archive and name it in the pull request.
- `tasks.md`, 1.2 `Outcome:` still says `cudaMalloc` and `cudaFree` have not
  run, which its last sentence contradicts, and it names two device cases by
  names the test file does not have (`AllocatesReusesAndFrees` and
  `ThrowsBadAllocForMoreThanItHas` are the real ones).

**SUGGESTION**

- `libs/gpu/include/gpu/device_memory_pool.hpp:22`: "stops allocating" does not
  hold for mixed alignments. Alternating 400 bytes aligned to 8 with 128 bytes
  aligned to 64, one at a time, frees and allocates on every request. By
  reading; no caller does it, since the kernels always ask for 256.
- `.agents/skills/bazel-patterns/SKILL.md` lists the package macros without
  `project_cuda_library`.
- No CI job runs the new device cases; `cuda-gpu.yml` runs `test_cuda` alone.

**Checks**

- `openspec validate --strict`, `task-format-check`: pass.
- `check`, run because the branch touches paths outside its `Change:` lines
  (`evaluation/performance/README.md`, `docs/internal/backlog.md`): stopped at
  `test-cpp`, as the BSDS500 download that `//evaluation/performance` needs is
  refused here (403). Every step before it passed. Run apart, without
  `//evaluation/performance/...`: `bazel test //...` 102 of 102 and
  `bazel build //...` pass. The steps after
  it, run one by one: `cpp-roots-check`, `py-test-exit-check`, `license-check`,
  `core-build` and `test-notebooks` pass, `docs-cpp` fails (above).
- Not rerun: the CUDA 12.6 build and the GTX 1060 runs; only `tasks.md` changed
  since the commit the latter tested (5debbb2).
- Left to CI: `//evaluation/performance/...`, and `cuda.yml`'s build.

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
