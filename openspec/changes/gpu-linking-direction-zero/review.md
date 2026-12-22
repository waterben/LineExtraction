# Review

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
