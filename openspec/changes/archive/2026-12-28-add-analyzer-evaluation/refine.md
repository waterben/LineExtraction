# Refine

No person was available, so no finding and no question was put to one. Each was
decided by the most conservative option; the decisions are `open` in
`decisions.md`.

## 2026-12-28 -- architecture

Baseline:

- The inspector's error value, angle difference and three checks are members of
  its window
  (`apps/line_analyzer/extensions/ground_truth_inspector/ground_truth_inspector.cpp`,
  `miscalculation`, `anglediff`, `checkDistance`, `checkLineAngles`,
  `computeCorrectLinesHelper`), as are its file reading and the conversion of
  normalized coordinates (`loadGroundTruthDataFromFile`).
- The accuracy panel already uses `AccuracyMeasure` and `GroundTruthLoader`.
  `AccuracyMeasure` counts its pairs and does not return them
  (`libs/algorithm/include/algorithm/accuracy_measure.hpp`, `evaluate`).
- `GroundTruthLoader::load_csv` takes a path, skips bad lines and has no bound
  (`libs/algorithm/include/algorithm/ground_truth.hpp`).
- `le_algorithm` binds both, on lists of segment objects.

Findings:

1. Correctness: the angle test refuses lines on a truth line (D-001). Decided:
   keep it, pin it by a test, add it to the backlog (task 1.1).
2. Compiler: the application does not build with `--config=release` because of
   an uninitialized point in the code that moves (`docs/internal/backlog.md`).
   The library is built that way, so task 1.1 validates a release build.
3. Security: ground truth files and image names are client input. Task 1.3
   bounds and checks them, images per file included, under AddressSanitizer;
   requests take bytes, never a path; the page shows names as text.
4. Cost: both measures compare every truth line with every line. The session
   bounds the pairs and matches (D-004).
5. Compatibility: `AccuracyMeasure` only gains `match`, and `load_csv` is not
   changed (D-005).
6. Order: the three work packages depend on each other in turn, and each
   `Depends:` line is needed.

## 2026-12-28 -- readiness

- Dry red: what the tasks' commands run today passes -- the tests of
  `libs/algorithm` (also under AddressSanitizer), its bindings and
  `python/lsfm_analyzer`, 140 browser tests, `web-check`, `license-check`,
  `core-build`, `doc-check-cpp`, the application's build and a release build of
  the bindings. The new tests are not written; what they miss was read in the
  code. The benchmark was not run.
- Checks: `tools/dev/check-available.sh` reports the `Validate:` commands
  available.
- Planned changes: no dependency, toolchain or recorded fixture changes, and no
  path under a project stop. Test data is written in the tests.
- Questions: none put to a person; D-001 to D-006 are `open` for the
  walkthrough.
- Grants: none (workflow standard).
- Size: no task split.
- Unknowns: none that needs a spike.
- Testing: `tdd`.

Verdict: ready: unattended
