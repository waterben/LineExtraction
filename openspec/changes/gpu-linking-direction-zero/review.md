# Review

## 2026-12-22 -- openspec-verify -- b5b76cb -- no CRITICAL, no WARNING, no SUGGESTION

Mode `first`. Base: `cuda` at 8e4b796, with `main` at dbaaef4 merged in. Recommended
for verify: opus (claude-opus-5-5); this turn runs claude-opus-5-6 and is the session
that did the work.

1. Completeness: all 3 tasks are ticked, and no `Deferred:` line is left.
2. Correctness: the scenarios on the winding edge, the weak edge and direction 0 are
   `LinksAWeakEdgeToItsSeed`, on the CPU and on a device. The device case fails at
   63ab9ab and passes at afcf99e.
3. Documents: the lister was run. `libs/gpu/README.md` needs no change; the backlog lost
   the three fixed entries; the current spec's sentence on direction 0 is stale until
   the archive applies the delta.
4. The commits after afcf99e change only comments under `libs/`.
5. Without a device: 105 tests of `//libs/...` and `//evaluation/performance/...` pass,
   `test_cuda` is skipped in a build without CUDA; with CUDA 12.6, 38 of 38 pass for
   `libs/gpu`, `libs/edge`, `libs/lsd` and `evaluation/performance`.

Left to CI: `make check`. Not run: the sanitizers and CUDA 13.

## 2026-12-22 -- WP-001 Follow direction 0 on the device -- afcf99e -- no CRITICAL, 1 WARNING, 3 SUGGESTION

Reviewer: an independent reviewer on opus (profile balanced), read-only.

- WARNING, fixed: the delta and `linking_kernel.hpp` said that `hysteresis_binary` is 1
  exactly where `hysteresis` holds a direction. For a zero-crossing seed that a later
  crossing marked with -2 it is not, on both backends. The delta now says which
  pixels are linked and what each map holds there; its scenario names a gradient source.
- SUGGESTION, no change: the assertion on both maps runs on a gradient source only. The
  Laplace cases compare both maps with the CPU's on the device, seeds of -2 included.
- SUGGESTION, fixed: `refine.md` cited a wrong line of the kernel.
- SUGGESTION, fixed: the backlog entry on the zero crossings moved to "Edge detection".

Checked without a finding: the kernel's rule against the CPU's in eight configurations
modeled on the CPU, with repeated seeds and seeds of -2; the borders of the new
test; the backlog's merge, entry by entry.
