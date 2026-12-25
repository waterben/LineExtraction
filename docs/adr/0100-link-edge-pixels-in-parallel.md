# ADR 0100: A line detector on the GPU links edge pixels by local rules

Status: Accepted
Date: 2026-12-22

## Context

`LsdCC` and `LsdCP` start from an edge map and follow each edge pixel by pixel. The
walk takes a pixel out of play once a chain has it, so what one chain finds depends
on all chains before it, and it cannot run on a device. A detector that takes its
edges from the GPU and walks on the CPU has to bring the edge map back for every
image. One that stays on the device needs another way to order edge pixels into
chains, and that way finds other chains.

Options:

- **Walk on the CPU, and only the stages before it on the device.** This is what
  `SwitchedEdgeSource` offers to the detectors that take an edge source, such as
  `LsdEL`; `LsdCC` and `LsdCP` make their own edge map and would have to accept one
  first. The segments would stay theirs, but the walk, the split and the fit would
  stay on one CPU thread.
- **Connected components by union-find labels**, as the hysteresis on the device
  labels edges. A label says which pixels belong together, not in which order, and a
  component can fork. The split needs an order.
- **A region growing per block of the image, merged at the block borders.** The
  result would depend on where the borders lie.
- **Links by local rules.** Every edge pixel claims at most one successor and keeps
  at most one of the pixels that claim it. Whatever the edges look like, such links
  form simple paths and cycles, and they do not depend on the order in which the
  pixels are visited.

The prototype in `libs/gpu` ([its description](../../libs/gpu/README.md#the-line-chain-detector))
tried the last one, once as code for the CPU and once as kernels, and
[its measurements](../../evaluation/performance/README.md#the-line-chains-beside-lsdcc)
compare it with `LsdCC`.

## Decision

A line detector that runs on the device from the image to the segments links edge
pixels by local rules:

1. An edge pixel claims a successor among the three neighbors ahead of it, and of
   the pixels that claim it keeps one predecessor. Each rule reads a fixed
   neighborhood.
2. Pointer jumping finds the head and the rank of every pixel, prefix sums bring the
   chains into order, and a cycle is cut before its first pixel in row-major order.
3. All chains are split at once, level by level, with the decision `LsdCC` takes for
   a range. The lines are fitted from integer prefix sums.
4. The rules are written once, in a header that both the CPU and the device compile,
   and the device gives the CPU's points, chains and ranges exactly.

The detector is one of its own beside `LsdCC` and `LsdCP`, with a name of its own,
because its segments are not theirs. It is no switched form of either: a class that
picks its backend at run time has to give the same result on both, so its CPU path
is the sequential form of the same rules, not `LsdCC`.

Of what the detectors on the CPU have beside this, the detector has the gap search and
the corner rule, as options with their names. Each was measured on the photos of York
Urban first and kept because it gains accuracy there; what does not is left out:

- **Gap search** (both detectors). A chain's last pixel that found no successor steps
  on in its direction for up to the allowed number of pixels and claims the head of
  another chain. The claims are settled by an atomic maximum at the claimed pixel,
  since the claimants no longer lie in its neighborhood. The search runs between
  linking and ranking, so the ranking sees joined chains. It raises the recall.
- **Corner rule** (both detectors). A mark on the ordered chain, from the directions of
  four steps around a point, that ends the chain there. It raises the F1.
- **A second turn towards the last step** (both detectors). Where none of the three
  neighbors ahead can follow, the walk also tries the one two turns off the pixel's
  direction, on the side of the step that led to the pixel. It would fit the pass of
  the gap search, but it gained nothing, so it is left out.
- **Complex search** (both detectors). It looks one pixel further ahead at a fork. It is a
  local rule with a larger neighborhood, but it lowered the F1, so it is left out.
- **Thick pixels** (both detectors). They are the corners the linking removes. Kept for the
  split and the fit, they only make short diagonal chains long enough to stay, which
  a smaller least length does too; kept for the fit alone, they change nothing. They
  are left out.
- **Patterns** (`LsdCP`). A pattern is a repetition of similar runs of equal steps,
  and `LsdCP` splits at the ends of patterns only. The split here considers every
  point, as `LsdCC`'s does, so it can also split inside a pattern, at the point that
  really is the farthest. Whether two runs belong to one pattern depends on the runs
  before them, and so does the merging of patterns that `LsdCP` offers instead of the
  split (`CP_MERGE`); neither has a counterpart. A variant that splits at direction
  changes only marks them by comparing neighboring steps and compacts them by a prefix
  sum.
- **False-alarm test.** Neither detector has one, and it is not part of this one. A
  later test would run per segment on the device, after the fit, with the tests
  `edge/nfa.hpp` has for the CPU as its reference.

Union-find labels have no place in the linking. They fit a hysteresis in which a
weak chain stays because it touches a strong one; here a chain needs a strong pixel
of its own, as in `LsdCC`.

## Consequences

- The segments are close to `LsdCC`'s in accuracy but not the same ones: on York
  Urban the F1 is at most 0.007 and the recall at most 0.012 below with the same
  settings. A program that needs `LsdCC`'s segments keeps using it.
- From image to segments, copies included, a GTX 1060 takes about a seventh of the time
  `LsdCC` takes on that machine's CPU at 1920x1080, and a thirteenth at 3840x2160. The
  linking is half of it, once it visits the edge pixels only and drops each pixel from
  the pointer jumping as soon as it has found its head.
- The result does not depend on the number of threads or on timing, so tests compare
  points, chains and ranges of the device with the CPU's exactly, and only the lines
  within a small tolerance.
- A rule that needs the state of an earlier chain cannot be added. Each new rule has
  to be local or work on ordered chains.
- The CPU form needs several threads to be as fast as `LsdCC`, which uses one. The
  rules let stripes of the image link independently; a walk like `LsdCC`'s cannot be
  divided that way.
- The arithmetic of the split and the fit has to round the same on both sides, so
  both avoid fused operations. A CPU build with `-march=native` may fuse them.
- A Sobel kernel of more than 7 taps is refused: from 9 taps on, a response can lie
  halfway between two whole numbers, and the device can round it otherwise than the
  CPU.
