# Proposal

## Why

The line chains of `libs/gpu` give the same segments on the CPU as on a CUDA
device, but on the CPU they take 2.5 times as long as `LsdCC`. A detector that
picks its backend at run time needs a CPU path that is worth taking, and
`docs/adr/0100-link-edge-pixels-in-parallel.md` names it as the condition for one.

## What Changes

- `link_chains` visits the edge pixels only, instead of every pixel of the image
  several times, and spreads the work over OpenCV's threads.
- `compare_line_chains --time` times the CPU form on all threads and on one.
- New measurements in `evaluation/performance/README.md`; the record, the package's
  README and the backlog say what now holds.

Non-goals:

- No other result: the points, the chains, the ranges and the lines stay the same.
- No change to the kernels, to the edge stage or to `LsdCC`.
- No class, policy, calibration or binding.

## Question

Can the line chains run on the CPU in no more time than `LsdCC` takes, without
changing what they find?

They do when both hold:

1. **Same result.** On York Urban and on random maps the points and chains equal those
   of the code before this change, and the device equals the CPU on the GTX 1060.
2. **Speed.** On the CPU of that machine, `detect_line_chains` with OpenCV's default
   number of threads takes at most the time of `LsdCC`, at 1920x1080 and at 3840x2160.
   The time on one thread is reported beside it.

## Impact

- Code: `libs/gpu` (`src/line_chains.cpp`, `src/line_rules.hpp`,
  `include/gpu/detail/line_chains.hpp`, `tests/test_line_chains.cpp`),
  `evaluation/performance` (`tools/compare_line_chains.cpp`, `BUILD.bazel`).
- Dependencies: none new.
- Documents made stale: `libs/gpu/README.md`, `evaluation/performance/README.md`,
  `docs/adr/0100-link-edge-pixels-in-parallel.md` and `docs/internal/backlog.md`,
  which describe the CPU form as sequential and slower than `LsdCC`.
- Staying accurate: `libs/gpu/python/README.md`, `libs/lsd/README.md`,
  `docs/adr/README.md` and every spec under `openspec/specs/`.
  Lister terms: `link_chains`, `detect_line_chains`, `compare_line_chains`.
- CI: `cuda.yml` compiles the kernels, which include the changed header. The device
  cases and the timings run by hand on a machine with a GPU.

## Decisions

- Threads, not only fewer visits: visiting the edge pixels only takes the linking on one
  thread down by about half, which is not enough, because the edge stage alone takes
  half of `LsdCC`'s time. The rules are local, so stripes of rows link independently.
- Stripes of 32 rows, whose number does not depend on the threads. A pixel is only
  written by the stripe that holds it, or, in a chain, by the one that holds the
  chain's head. The result is the same for any number of threads.
- Following only the chains with a pixel above the upper threshold was tried and is
  slower: on the frame that is timed they hold 86 percent of the edge pixels, and
  looking the links up on demand costs more than it saves.
- Profile balanced: a test compares the result exactly.
