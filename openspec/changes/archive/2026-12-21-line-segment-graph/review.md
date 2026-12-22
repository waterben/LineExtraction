# Review

## 2026-12-21 -- openspec-verify -- b271b18 -- no CRITICAL, one WARNING

Mode: first.

- Completeness: all seven tasks are ticked with an outcome.
- Correctness: each named test exists and passed at this commit.
- Coherence: the code follows the proposal's Decisions; no unchanged document
  describes the old behavior.
- Checks run: strict validation, task format, lint, C++ format, clang-tidy on the
  new sources, header comments, mypy, license check, and the three test targets.
- WARNING: the core-only build and the full gate were not run here; CI runs both.

## 2026-12-21 -- fresh-context reviewer (task loop) -- c433c9c.. -- WP-002 Export junctions and bind the graph

Four findings, all fixed in the commit that adds this section:

- `evaluate_junctions` crashed on covariances given as a list and on a singular
  one: both are converted or refused with a ValueError, with tests.
- The normalized error was documented as 2 for right covariances whatever the
  threshold: the docstring states the condition.
- The backlog entry on `LsdCC` and `LsdCP` blamed one defect on the wrong class
  and missed another: corrected.
- The `LsdEP` overload and the gradient arguments were not covered by a test: they are.

## 2026-12-21 -- fresh-context reviewer (task loop) -- 2c97ec7.. -- WP-001 Build and validate the graph

Seven findings, all fixed in the commit that adds this section:

- Dropping a branch could leave two parallel segments as a validated T: the rest
  must now fix a point. `LineGraph.DropsOnlyTheBranchWithoutEdges` fails without it.
- Dropping a branch also dissolved a legitimate bend of one chain: it stays, same test.
- A NaN segment made the pair search run out of memory: segments without a
  direction or with a non-finite coordinate are set apart,
  `LineGraph.SetsUnusableSegmentsApart`.
- `occlusions` promised more than it holds: the comment and README now say that
  only a T is marked. Marking X as well was considered and left out, since `types`
  already tells it and a checkerboard crossing is a real point.
- The README gave measured ranges as what the test holds: both are now stated.
- The README named the wrong detectors for support points: corrected.
- The mean gradient along a segment is written by hand beside `lsfm::Mean`: kept,
  as `Mean` reads out of bounds for a segment outside the image; the comment says so.
