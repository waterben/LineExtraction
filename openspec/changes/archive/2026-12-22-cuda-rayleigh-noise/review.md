# Review

## 2026-12-22 -- openspec-verify -- fa33b49 -- no CRITICAL, no WARNING, 2 SUGGESTION

Mode `first`. Base: `cuda` at 7654492, merged into the branch. Recommended for verify:
opus (claude-opus-5-5); this turn runs claude-opus-5-6 and is the session that did the
work.

- SUGGESTION, D-001 is `defaulted`: the bound on phase congruency for noise method -2
  holds for equal fullest bins. Open to review with `openspec-walkthrough`.
- SUGGESTION, D-002 is `defaulted`: `hist` finds the bin of a value from its size. Open
  to review with `openspec-walkthrough`.

What was checked:

1. Completeness: all 6 tasks are ticked, and no `Deferred:` line is left.
2. Correctness: each new scenario has a named test that passes: the Rayleigh estimate
   (`PhaseCongruencyCpuPath`, `TheFilterBankReproducesTheCpuResults`, the two black
   image cases, `PhaseCongruencyDeviceMatchesCpu`), an unknown method (the list of
   refused specs in `test_frequency.cpp`, `test_le_gpu.py`), two odd DFT sides (45x75 and
   243x375) and Python. The scenarios of the renamed requirement are unchanged.
3. Documents: the lister was run in full. The three READMEs are up to date; the current
   `gpu-frequency-filters` spec is stale until the archive applies the delta.
4. The device runs were at accebb6. The merge of `cuda` after them changes neither
   `frequency.cpp`, `frequency_cuda.cpp`, `test_frequency.cpp` nor `matlab_helpers.hpp`.
5. After that merge, `//libs/gpu/...`, `//evaluation/performance/...` and `//libs/edge/...`
   build with CUDA 12.6 and pass, 30 of 30 tests, without a device.

Left to CI: `make check`, the build without CUDA after the merge, clang-tidy on the
whole tree and the wheel build. Not run: the sanitizers and CUDA 13.

## 2026-12-22 -- WP-001 and WP-002 -- 7ff8f85..f023a20 -- 2 WARNING, 2 SUGGESTION

One review of both work packages together, by a fresh-context reviewer (opus). All
four findings were fixed in the commit that adds this section.

- WARNING, `matlab_helpers.hpp`: `hist` read out of bounds for a value in a bin with an
  infinite edge, because the first guess was NaN. Reproduced as a crash by three new
  cases of `PutsAValueInTheBinWhoseEdgesHoldIt`, then fixed.
- WARNING, `gpu/frequency.hpp`: the comment on `kSqf` still said that two odd DFT sides
  give NaN. Removed.
- SUGGESTION, `test_frequency.cpp`: no device case held a black image with noise method
  -2. Added `ABlackImageHasNoPhaseCongruencyOnADevice`.
- SUGGESTION, `test_frequency.cpp`: the device case applies the bound to -2 without the
  spec's condition on the bins. A comment there says what a failure for -2 alone can
  mean.
