# Refine

## 2026-12-22 -- readiness

- Boundary: no component moves. `lib_gpu` gains a class and a private pair of
  buffers; its public headers still name no CUDA type (D-001).
- Coupling: the checks, the choice and the removal of segments without a line leave
  `ChainSwitch` for free functions in `chain_switch.hpp`, which `LsdChains` and the
  stream share. The thread that builds `LsdChains` agreed.
- Compatibility: nothing existing changes its interface or its results.
- Checks: the device cases run in no cloud session and no CI job. They run on the
  owner's GPU machine before the pull request leaves its draft reading, on Linux
  and Windows. Everything else runs here.
- Questions became D-001 to D-003.

Verdict: ready: unattended
