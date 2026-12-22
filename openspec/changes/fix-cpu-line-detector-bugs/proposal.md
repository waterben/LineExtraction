# Proposal

## Why

Three defects of the CPU line detectors lose edges, stop a class from
compiling, or read memory outside the image:

- `lsfm::hysteresis_binary` converts the direction map to `uchar`, where -1
  (no edge) and direction 0 both become 0. It therefore stops at an edge pixel
  of direction 0 that is not itself a seed, while `lsfm::hysteresis` follows
  it. `LdHough`, `LsdLd` and so `LsdHough` read the binary map and lose parts
  of long edges.
- `LsdLdES` compiles in no program: its `const` `imageData()` changes
  `imageData_`, which is not `mutable`, and `detect()` calls members that its
  line detector does not have.
- The non-maximum suppression in `edge/nms.hpp` reads outside the image for an
  `nms_border` of 0, and for one that covers the image, where its row loop
  starts past the last row and never meets its end condition.

## What Changes

- `hysteresis_binary` follows the same pixels as `hysteresis` and
  `hysteresis_edgels`. **The segments `LsdHough` finds change**, and so does
  its `canny_map` layer.
- `LsdLdES` compiles with `LdHough` as its line detector, detects segments,
  honors the `flags` its constructor takes and hands the constructor's
  thresholds to its own edge source as well.
- `FastNMS8`, `FastNMS4` and `PreciseNMS` keep a border of at least the pixel
  their neighbor reads need, and report no edge for an image the border
  covers. A border of 1 or more that leaves an interior gives the results it
  gave before.
- `PreciseZC` writes -1 for a pixel without a gradient. It left such an entry
  unwritten, and an unwritten 0 would now count as an edge.

Non-goals: the borders of the zero crossing detectors in `edge/zc.hpp`, whose
loops have the same defect, which goes on the backlog; the GPU code, which is
not on this branch's base.

## Question

Do the three defects reproduce in tests that fail before their fix and pass
after it, with every other test of `libs/edge` and `libs/lsd` unchanged? Yes is
the answer that lands the change.

## Impact

- `libs/edge/include/edge/hysteresis.hpp`, `libs/edge/include/edge/nms.hpp`,
  `libs/edge/include/edge/zc.hpp`, `libs/lsd/include/lsd/lsd_ld.hpp` and their tests.
- Consumers whose results move: `LdHough`, `LsdHough`, `LsdHoughP`, the
  `hysteresis_binary` of the Python edge sources, the performance evaluation's
  `Lsd Hough` entry and the line analyzer.
- Made stale: the `LsdHoughP` scores in `evaluation/python/results.md`, its
  presets in `resources/presets/lsd_presets.json` and their copy in
  `apps/line_analyzer/README.md`, which are measurements and need a new
  evaluation run, not an edit; the backlog records it.
  `libs/edge/README.md` and `libs/lsd/README.md` stay accurate;
  `libs/edge/python/README.md` gave the wrong values for the binary map and is
  corrected.
- `docs/internal/backlog.md` gains the zero crossing item, the Hough one and
  four defects of the line tracer and `LsdLdES` found on the way.
- Lister terms: `hysteresis_binary`, `nms_border`, `LsdLdES`, `lsd_ld`,
  `FastNMS8`, `FastNMS4`, `PreciseNMS`, `LsdHoughP`

## Decisions

- `hysteresis_binary` shares `detail::hysteresis_map` with the other two
  functions instead of keeping a second copy of the tracking loop, so the three
  cannot diverge again.
- A border below 1 is raised to 1 rather than rejected: a caller that passes 0
  gets the widest result the 3x3 neighborhood allows.
- `PreciseNMS` is fixed with the two fast variants because it takes the same
  `nms_border` through `NonMaximaSuppression` and has the same loops.
- The `PreciseZC` entry is part of this change because the `hysteresis_binary`
  fix would otherwise make its unwritten entries visible as false edges.
- Profile balanced: a small change across two libraries, one part of which
  moves computed results, so the reviews run on the stronger model.
