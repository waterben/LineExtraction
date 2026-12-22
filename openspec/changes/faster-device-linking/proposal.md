# Proposal

## Why

From image to segments, the line chains take 14 ms for a 1920x1080 frame on a
GTX 1060 and 50 ms for 3840x2160. 10 and 41 ms of that link the edge pixels. A drone's
camera has 33 ms per frame for everything, so the linking is where time has to come
from.

## What Changes

- The linking finds successors for the edge pixels only, and lets them claim their
  successor with one atomic operation each instead of a search through two rings of
  neighbors.
- The ranking goes on with the pixels that have not found the head of their chain
  yet, and stops when none is left, instead of visiting every edge pixel in every
  one of 20 passes, twice where a cycle is cut.
- Chains that are too short or too weak are dropped before they are put in order.
- What decides between claimants is one number, computed by one function for the CPU
  and the device.
- New measurements in `evaluation/performance/README.md`; the package's README, the
  record and the backlog say what now holds.

Non-goals:

- No other result: points, chains, ranges and lines stay the same.
- No change to the edge stage, the split, the fit or the download.
- No class, policy, calibration or binding.

## Question

How much of the linking's time was work that need not be done?

The change is worth merging when both hold on the GTX 1060:

1. **Same result.** The device equals the CPU form exactly in points, chains and
   ranges, in every case of `LineChainsOnDevice`.
2. **Speed.** The linking takes at most half the time it took, at 1920x1080 and at
   3840x2160.

## Impact

- Code: `libs/gpu` (`src/chain_kernel.cu`, `src/line_rules.hpp`,
  `src/line_chains.cpp`).
- Dependencies: none new.
- Documents made stale: `libs/gpu/README.md`, `evaluation/performance/README.md`,
  `docs/adr/0100-link-edge-pixels-in-parallel.md` and `docs/internal/backlog.md`,
  which describe the passes and their time.
- Staying accurate: `libs/gpu/python/README.md`, `docs/adr/README.md` and every spec
  under `openspec/specs/`. Lister terms: `chain_kernel`, `line_rules`.
- Other work: the pull request that makes the CPU form faster changes
  `line_chains.cpp` first; this change comes after it.
- CI: `cuda.yml` compiles the kernels. The device cases and the timings run by hand
  on a machine with a GPU.

## Decisions

- A list of unfinished pixels, not a fixed number of passes. On the 1920x1080 frame
  467232 of 746590 edge pixels have not found their head after one pass, 150932 after
  three and 25554 after five, so the lists hold about 1.1 million pixels in all passes
  together, where the fixed passes visit 30 million.
- In place, not from one array to another: a pixel's state is one 64-bit word, and any
  state of its target, old or new, gives a valid next one. What the passes end with
  does not depend on the order of the threads.
- Cycles are what is left when a pass finishes no pixel. They are cut and ranked by
  themselves, 3682 pixels on that frame, instead of ranking everything again.
- One 64-bit key per claim, with an atomic maximum at the successor. The parts of the
  key fit: 1 bit for a claimed claimant, 2 for the turn, 31 for the magnitude and 30 for
  the pixel's number.
- Profile balanced: intricate parallel kernels whose result a test compares exactly.
