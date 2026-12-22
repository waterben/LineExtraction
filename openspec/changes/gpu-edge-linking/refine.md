# Refine

## 2026-12-22 -- architecture

Baseline: `hysteresis`, `hysteresis_binary` and `hysteresis_edgels` are the non-virtual functions of `EdgeSourceI` (`libs/edge/include/edge/edge_source.hpp:85`). `LsdHough` calls `hysteresis_binary` once per image (`libs/lsd/include/lsd/lsd_ld.hpp:364`) and the other two only for display. The only use of `ThresholdOtsu` with an edge source builds the estimator from the magnitude's maximum and applies it to the magnitude (`examples/notebooks/demo_3d_recon_synthetic.ipynb`), so the maximum has to come from the device as well.

- Compatibility: three functions become virtual, which changes the class layout for no one outside this repository's own builds; no override of their names exists in the tree.
- No new dependency. OpenCV's CUDA connected components would need another module in the overlay; the kernel here is small.
- The CPU's binary linking treats direction 0 as no edge. Applied: a non-goal, a decision and a backlog item.

## 2026-12-22 -- readiness

- Checks: every `Validate:` command runs here; the device cases skip here and run by hand on a machine with a GPU.
- Planned, not stumbled on: no toolchain, dependency, recorded contract or golden changes.
- Grants: none (workflow standard).
- Testing mode: test-after, D-003.

Verdict: ready: unattended
