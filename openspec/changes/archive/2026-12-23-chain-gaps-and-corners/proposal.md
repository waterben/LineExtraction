# Proposal

## Why

`LsdChains` runs on a CUDA device from the image to the segments, but it finds less than
`LsdCC` where that detector joins chains over small gaps: with the parameters
`DetectorProfile` picks for a photo, its recall on York Urban is 0.008 below `LsdCC`'s
without a gap search and 0.018 below `LsdCC`'s with one. `LsdCC` also has three flags
whose use for the chains was open.

Measured on York Urban (102 photos) and, to check the result on photos that played no
part in the choice, on Wireframe (462 photos), with the annotations counted from
pixel 0 and segments matched at 10 and 5 pixels:

- A gap search raises the recall by 0.008 and 0.012 and leaves the F1 as it is or
  raises it slightly.
- The corner rule raises the F1 at 10 pixels by 0.004 to 0.005 with the default
  parameters and by 0.001 to 0.002 with the adaptive ones, and the F1 at 5 pixels by
  0.004 to 0.005 with both. With the default parameters it costs 0.004 to 0.005 of
  recall at 10 pixels.
- Thick pixels do what a shorter least length does. With the default parameters they
  lower the F1 by 0.012, as 9 instead of 10 pixels do. Used in the fit alone they
  change nothing.
- The complex search lowers the F1.
- A second turn towards the last step, which ADR 0100 lists beside the gap search,
  lowers the F1 a little with the default parameters and changes nothing with the
  adaptive ones.

## What Changes

- `LsdChains` gets the setting `maxGap`, the named value `edge_max_gap`, 0 by default as in
  `LsdCC`: the last pixel of a chain looks up to this many pixels further on for the
  first pixel of another chain, and both become one.
- It gets the setting `flags`, the named value `line_flags`, 0 by default as in `LsdCC`, which
  takes `CC_CORNER_RULE` alone: chains are cut where they turn sharply.
- Both work the same on the CPU and on the device, to the last point.
- **BREAKING** The constructor and the Python class take the settings in `LsdCC`'s
  order, so the largest gap stands before the error distance. No release has the class.
- `LineStreamSettings` and `le_gpu.LineStream` get both settings.
- `compare_line_chains` compares both detectors without gaps and with the corner rule too.

Non-goals:

- No complex search, no thick pixels and no second turn: they gain no accuracy.
- No new defaults, and no preset or profile for `LsdChains`.
- No Sobel kernel of 7 taps.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `gpu-line-detector`: two more settings, and what the gap search and the corner rule do.
  `gpu-line-stream` already asks for the settings of `LsdChains`, whichever they are.

## Impact

- Code: `libs/gpu` (`lsd_chains.hpp`, `line_stream.hpp`, `detail/chain_switch.hpp`,
  `detail/line_chains.hpp`, `line_rules.hpp`, `line_chains.cpp`, `line_chains_cuda.cpp`,
  `chain_kernel.*`, `segment_kernel.*`, `chain_switch.cpp`, tests), `libs/gpu/python`,
  `evaluation/performance/tools/compare_line_chains.cpp`.
- Dependencies: none added.
- Documents made stale: `libs/gpu/README.md`, `libs/gpu/python/README.md`,
  `docs/adr/0100-link-edge-pixels-in-parallel.md`, `docs/internal/backlog.md`,
  `evaluation/performance/README.md`.
  Lister terms: `--path libs/gpu --term LsdChains --term compare_line_chains`.
- CI: `.github/workflows/cuda.yml` compiles the GPU path; the device cases skip
  without a device and run on the owner's GPU machine.

## Sequence

It stands on `LsdChains` and `LineStream`. The descriptors of a frame, which are
developed beside it, read the segments and the gradient the detection leaves on the
device and do not depend on how the chains were found.

## Decisions

- The gap search claims a pixel that no neighbor claims, so a chain is joined at its
  first pixel and never in its middle. `LsdCC` can also join in the middle; the rules
  here give every pixel one predecessor, and the middle has one.
- Only a pixel that found no successor searches. One whose claim was refused lies at a
  fork, where another chain goes on. Letting it search too changed the recall by less
  than 0.001.
- The search ends at any edge pixel in its way, not only at one that a chain holds: that
  needs no knowledge about chains and measured the same.
- Of several claims over gaps the shortest gap wins, then the straight one, then the
  first claimant. The magnitude plays no part, since 64 bits do not hold it beside the
  gap.
- The corner rule cuts the ordered chains before the split and leaves the points and the
  chains of the result as they are. Around one corner several points can meet the rule;
  only the first of a run of cuts counts.
- `line_flags` keeps `LsdCC`'s numbers, so that a set of parameters fits both detectors, and
  refuses the flags the chains do not know instead of ignoring them.
- ADR 0100 is updated in place: it announced the gap search and the flags, and now says
  which of them exist and why the others do not.
- Profile balanced: two local rules in a structure that exists.
