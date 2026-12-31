# Refine

No person was available, so no finding and no question was put to one. Each was
decided by the most conservative option; the decisions are `open` in
`decisions.md`.

## 2026-12-27 -- architecture

Baseline:

- The session offers 7 detectors in double precision
  (`python/lsfm_analyzer/session.py:40-51`), and the requests `detector` and
  `set_detector` answer every preset name for each of them
  (`python/lsfm_analyzer/protocol.py:91-93`).
- A color file is converted to gray when it is decoded
  (`python/lsfm_analyzer/session.py:283`).
- The application registers its detectors in
  `apps/line_analyzer/src/main.cpp:67-114`; `LsdEL RCMG` alone takes color
  (`main.cpp:114`).
- The variant types are in the application and include the contrib header
  `susan.hpp` (`apps/line_analyzer/src/el_variants.hpp:31`); the evaluation
  module depends on them there (`evaluation/python/BUILD.bazel:21`).
- The web server adds installed tools by entry points
  (`python/lsfm_analyzer/server.py:72-82`); there is none for detectors.
- `PresetStore::carry_over` exists in C++
  (`libs/algorithm/include/algorithm/preset_store.hpp:167`) and has no binding.

Findings:

1. Boundary: the new SUSAN targets reach third-party code, and the table that
   draws that boundary is `third-party/contrib/README.md:72-80`. Decided: keep
   its edit as task 4.3, though the `vendored-code` stop covers it (D-010).
2. Coupling: bindings must not depend on the application, nor the core on
   contrib code. Already planned: task 1.1 moves the types into `libs/lsd` with
   SUSAN apart, and contrib plugs in by entry points (tasks 2.2, 4.2), recorded
   in an ADR.
3. Compatibility: the preset list of an answer now depends on the detector, and
   the phase congruency filters accept fewer numbers of scales (D-008). Both are
   stated in the proposal's Interfaces or `decisions.md`.
4. Behavior without a test ahead: none found. The moved types are compared by
   the existing `evaluation/python/tests/test_el_variants.py`, and the gray
   pipeline does not change.
5. Security: a client value can keep a detection from returning (task 1.4). The
   contrib detectors keep Python's lock (D-007).
6. Order: the contrib work is the last work package, so that the stop at task
   4.3 comes after everything else. Its `Depends: WP-003` is meant: with a
   shorter line a wave could run it beside the page's work and the stop would
   end the run with that unfinished, and task 4.2 removes the backlog entry,
   which is done only when the page is.

## 2026-12-27 -- readiness

- Dry red: the existing suites that the tasks name pass today -- 44 Bazel tests
  of `libs/lsd`, `libs/imgproc`, the `lsd` and `algorithm` bindings,
  `python/lsfm_analyzer` and two of `evaluation/python`, and 116 browser tests.
  `web-check`, `adr-check`, `license-check`, `doc-check-cpp`, `core-build` and
  the builds of the application and the contrib wheel pass too. The new tests
  were not written; what they miss today was read in the code, and the hang of
  task 1.4 was reproduced.
- Checks: `tools/dev/check-available.sh` reports every `Validate:` command
  available. `//python:all` has no test until task 4.2 adds one.
- Planned changes: no dependency, toolchain or recorded fixture changes. One
  project stop is planned and cannot be granted: `vendored-code`, task 4.3.
- Questions: none put to a person; D-001 to D-010 are `open` for the
  walkthrough.
- Grants: none (workflow standard).
- Dependencies: `waves deps` reports each as `undeclared`, none as `disjoint`;
  all kept.
- Size: no task split. Task 1.1 names many files for one move.
- Unknowns, probed on the built modules, no spike: the fifteen variants take
  images of 1x1, 3x3, 5x200 and 64x65 pixels; of the extreme values tried only
  100000 phase congruency scales did not return; resize, noise and blur take
  three channels. At 2 MP a variant took 0.5 to 2.5 s in a build not set up for
  timing; task 2.5 measures a release build.
- Testing: `tdd`.

Verdict: ready: workpackage -- a person approves or makes the edit of third-party/contrib/README.md at task 4.3, the last task; the vendored-code stop has no grant
