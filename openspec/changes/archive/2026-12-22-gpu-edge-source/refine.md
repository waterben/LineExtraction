# Refine

## 2026-12-22 -- architecture

Baseline: every detector defaults its edge source to `EdgeSourceGRAD<DerivativeGradient<uchar, short, int, FT, SobelDerivative, QuadraticMagnitude>, NonMaximaSuppression<short, int, FT>>` (`libs/lsd/include/lsd/lsd_el.hpp:63`, `lsd_ep.hpp:55`, `lsd_hcv.hpp:33`, `lsd_ld.hpp:249`) and holds it by value; `EdgeSourceI`'s getters are virtual (`libs/edge/include/edge/edge_source.hpp:26`), and segment detection, splitting and the NFA read the source through them (`edge_segment.hpp:331`, `split.hpp:592`, `nfa.hpp:115`). `FastNMS8` and `FastNMS4` compute in the magnitude type, `int` here (`nms.hpp`), so their products overflow above a response of 2^31 / 79 109, 27 145.

- `lib_gpu` starts to depend on `lib_edge`. Neither `lib_edge` nor `lib_lsd` depends on `lib_gpu`, so there is no cycle; `lib_lsd` is a dependency of the tests alone. Applied: the proposal's Impact list says so.
- Compatibility: `DerivativeGradient` gains one getter; no signature changes. `SwitchedGradient`'s spec holds, and its test covers the move in 1.1.
- No untrusted input beyond images, which the CPU source reads as well.

## 2026-12-22 -- readiness

- Dry red: the test file of 1.2, 1.3 and 2.1 does not exist yet; read, not run. 1.1 has no test of its own.
- Checks: every `Validate:` command runs here; the device cases skip here for want of a GPU and are run by hand on a machine with one, which the pull request records.
- Planned, not stumbled on: no toolchain, external dependency or recorded contract changes.
- Questions: none left; three are `defaulted` decisions.
- Grants: none (workflow standard).
- Dependencies: WP-002 fills in the device side of the stage WP-001 defines, so it stays.
- Testing mode: tdd stands. The device cases of 2.1 can only be seen red on a machine with a GPU; here the red step is that they do not compile or skip.

Verdict: ready: unattended
