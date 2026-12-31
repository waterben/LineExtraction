# Review

## 2026-12-28 -- openspec-verify -- d03eda8 -- 0 CRITICAL, 0 WARNING, 0 SUGGESTION

Mode: delta, since 0a43c3c, run in the main conversation. The commits were moved
onto `origin/main` after the earlier step and the refusal-message change merged;
they applied without a conflict.

- The four warnings are resolved: the position is optimized on the linear Sobel
  magnitude, the spec and the proposal describe the significance as built, the
  side rule is named under Impact, and the join comparison covers 10,000 lines.
- No affected document reads as stale.

Checks on d03eda8: the `libs/algorithm` and `lsfm_analyzer` Bazel tests,
test-browser, web-check, lint, format-check-py, typecheck-py,
hollow-tests-check, adr-check, task-format-check, format-check-cpp, lint-cpp,
license-check, proposals-check and `openspec validate --all --strict` pass.

## 2026-12-27 -- openspec-verify -- 0a43c3c -- 0 CRITICAL, 4 WARNING, 1 SUGGESTION

Mode: `first`. Base: `d065b73` (the earlier step this branch is stacked on),
also given to the document lister instead of `origin/main`. Model:
`claude-sonnet-5-6` (recommended for verify: opus, `claude-opus-5-5`, effort
medium).

### WARNING

1. **Optimize position maximizes the mean squared magnitude.**
   `python/lsfm_analyzer/tools.py:505-506` passes `_magnitude(view)`, which for
   all seven built-in detectors is the layer `mag`, the squared magnitude.
   `specs/analyzer-tools/spec.md:6` requires the highest mean gradient
   magnitude. The optima differ: with a step of 200 over x 40-87 at y 29.5, one
   of 150 over x 88-159 at y 33.5, a line at y 32 and a shift of 3, the squared
   layer moves it to y 30 and the linear magnitude to y 33. The join tool
   already reads the linear Sobel magnitude. The package README states that
   `mag` is squared. Fix in `openspec-apply` (test first), or amend the
   requirement with `openspec-update`.
2. **The orientation filter does not judge a line by its own normal.**
   `python/lsfm_analyzer/tools.py:668-673` takes the larger value of the line
   and of the line with the flipped normal; `specs/analyzer-tools/spec.md:35`
   says agreement "with its normal". The number of tests is not doubled for the
   second side (0.3 in `-log10`). README and task 2.1 record the behavior; the
   spec does not. `openspec-update`.
3. **The proposal does not describe the significance as built.**
   `proposal.md:47` says "as the application computes it" and `proposal.md:16`
   says the measure "moves" into the library. The library differs: H(u) counts
   non-zero pixels only (`line_nfa.hpp:110`; the application counts every pixel
   at least u in the numerator), a pixel with gx = gy = 0 is not aligned
   (`line_nfa.hpp:168`; the application reads it as angle 0), and tau <= 0 or p
   outside (0, 1) is refused (`line_nfa.hpp:148`; the application's controls
   allow p = 1, not tau below 1). The application also keeps its own copy in
   `apps/line_analyzer/extensions/nfa_filter/nfa_filter.cpp`, so the two give
   different values. The spec wording admits all three differences.
   `openspec-update`.
4. **Scenario "Many lines" is not proven at its size.**
   `specs/analyzer-tools/spec.md:28` names ten thousand lines;
   `libs/algorithm/tests/test_line_continuity.cpp` compares at most 252. Task
   1.2's `Outcome:` records a 10,000-line run with equal end points, which no
   test repeats. `openspec-apply`, or restate the scenario.

### SUGGESTION

1. The side rule (`line_continuity.hpp:659,680`) also changes the normals, and
   with them the end point order, that the Qt Continuity Optimizer returns. The
   proposal's Impact list names nothing under `apps/`. The extension's README
   says nothing about normals and stays accurate.

### Checks

- Completeness: all 4 tasks ticked; the 7 requirements are all covered. No
  `decisions.md`, no `Deferred:` line.
- `tools/openspec/node_modules/.bin/openspec validate
  add-analyzer-line-optimizers --strict` and `task-format-check` passed.
- `python3 -m tools.ci.targets run check` passed (exit 0), run because
  `libs/algorithm/python/README.md` and
  `python/lsfm_analyzer/tests/test_server.py` are on no task's `Change:` line.
  It included `test-cpp`, `license-check`, `core-build`, `test-notebooks` and
  `test-browser` (90 passed).
- Documents: no listed unchanged document describes old behavior. No assertion
  in an existing test was weakened.
- Left to CI: the sanitizers, which never run by themselves. More than 500
  lines changed under `libs/`:
  `gh workflow run sanitizers.yml --ref claude/analyzer-step-2 -f sanitizer=all`.

## 2026-12-27 -- fresh-context reviewer (task loop) -- WP-002.. -- WP-003 The page runs the tools and shows the difference

- fix: a repetition could be applied twice, and a partly failed one shortened
  what the next detection offered. It is offered once per detection and keeps
  the earlier tool steps.
- fix: other views were not told when a detection dropped steps but found the
  same lines.

## 2026-12-27 -- fresh-context reviewer (task loop) -- WP-001.. -- WP-002 The analyzer offers the three tools

- fix: the orientation measure dropped true edges of a detector whose normals
  do not follow the gradient. Both sides are scored and the larger counts.
- fix: a tool run that sent a selection it never read was not repeatable.
- fix: a repeated tool that changed nothing fell out of the recipe.
- fix: joining by gradient compared the threshold with a squared magnitude on
  some detectors. It reads the linear Sobel magnitude.
- fix: optimizing with no range recorded a step for rounding alone.

## 2026-12-27 -- fresh-context reviewer (task loop) -- 5e20a07.. -- WP-001 The library measures and joins lines

- fix: the search grid could leave out a mergeable pair where rounding spread
  one end over four cell columns. It holds four per end and compares all lines
  beyond that.
- fix: the binding package's README did not list the two new functions.
