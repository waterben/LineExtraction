# Tasks

## 1. WP-001 The library measures and joins lines

Depends: none
Covers: Lines are filtered by significance; Broken lines are joined

- [x] 1.1 Give each line its number of false alarms in the library and in Python
  - Test: `libs/algorithm/tests/test_line_nfa.cpp`, `libs/algorithm/python/tests/test_le_algorithm.py` -- fail today because there is no line significance
  - Change: `libs/algorithm/include/algorithm/line_nfa.hpp`, `libs/algorithm/BUILD.bazel`, `libs/algorithm/tests/test_line_nfa.cpp`, `libs/algorithm/python/src/algorithm_binding.cpp`, `libs/algorithm/python/src/algorithm_binding.hpp`, `libs/algorithm/python/src/module_le_algorithm.cpp`, `libs/algorithm/python/BUILD.bazel`, `libs/algorithm/python/tests/test_le_algorithm.py`, `libs/algorithm/README.md`
  - Validate: `bazel test //libs/algorithm/...`
  - Outcome: `line_nfa_contrast` and `line_nfa_orientation` in `line_nfa.hpp`, bound to `le_algorithm` for `LineSegment_f64`. Two values differ from the application's on purpose: H(u) counts non-zero pixels only (the application gives a share above 1 for u = 0), and a pixel without a gradient is not aligned (the application counts it as angle 0). `libs/algorithm/python/README.md` lists both functions. `bazel test //libs/algorithm/...` passed
- [x] 1.2 Join lines with a search grid, with the pairwise result and the first line's side kept
  - Test: `libs/algorithm/tests/test_line_continuity.cpp` -- characterizes the pairwise result on random lines before the grid; the side test fails today
  - Change: `libs/algorithm/include/algorithm/line_continuity.hpp`, `libs/algorithm/tests/test_line_continuity.cpp`, `libs/algorithm/BUILD.bazel`, `libs/algorithm/README.md`
  - Validate: `bazel test //libs/algorithm/...`
  - Outcome: the pairwise characterization passed on the unchanged loop and on the grid; the side test failed before the rule. 10,000 random lines, optimized build: 8.4 s before and 0.25 s after over 1000 x 1000 px, 4.9 s and 0.03 s over 4000 x 4000 px, with the same end points. The test glob finds the new file; its comparison on 10,000 lines takes about 35 s unoptimized, so `BUILD.bazel` gives it a test of size medium. A review found that the grid dropped a column of cells when rounding made one end reach four; the two tests added for it failed, then passed with room for four. `bazel test //libs/algorithm/...` (8 of 8) and `format-check-cpp` passed

## 2. WP-002 The session optimizes, joins and filters

Depends: WP-001
Covers: Line positions are optimized; Broken lines are joined; Lines are filtered by significance; The lines before a step are kept; Tool steps are repeated

- [x] 2.1 Offer the three built-in tools on a session
  - Test: `python/lsfm_analyzer/tests/test_tools.py` -- fails today because the tools do not exist
  - Change: `python/lsfm_analyzer/tools.py`, `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/BUILD.bazel`, `python/lsfm_analyzer/tests/test_tools.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: `Optimize position`, `Join broken lines` and `Filter by significance` are built in; `ToolView` has `layers`, and the row-to-segment helper moved to `tools.py`. `BUILD.bazel` needed no change. `test_protocol.py` and `test_server.py` changed too: they name the listed tools. The detectors' `mag` layer holds the squared magnitude, so a join with the gradient reads the Sobel magnitude of the prepared image instead (`threshold` 50, a step of one gray value is 4). `Optimize position` maximizes the linear Sobel magnitude too, as the application does by default. The `orientation` filter counts the better side of a line, as `LsdHoughP`'s normals do not follow the gradient. An optimized line within 1e-9 px of its row keeps the row. The nearest interpolations seldom move a line, the objective being constant in steps. `bazel test //python/lsfm_analyzer:all` passed
- [x] 2.2 Answer the lines before the last step and repeat tool steps
  - Test: `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/tests/test_protocol.py` -- fail today because both are unknown
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/protocol.py`, `python/lsfm_analyzer/widget.py`, `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/tests/test_protocol.py`, `python/lsfm_analyzer/tests/test_widget.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: `Session.previous_lines`, `repeatable` and `repeat_steps()`; the ops `before` and `repeat_steps`; `lines`, `steps` and every line-changing answer carry `repeatable`, `detect` does not. A tool run is left out of `repeatable` only if the tool read the selected line. A repeated tool makes a step even if it changes nothing. The steps are repeated once: `repeatable` is then empty until the next detection or until every repeated step is undone, and a history of repeated steps alone keeps the earlier ones. The widget tells its views when the steps or `repeatable` change, a detection included, which keeps their selection. After this, `web-check`, `test-browser` (90 passed), `lint`, `format-check-py`, `typecheck-py`, `hollow-tests-check`, `bazel test //python/lsfm_analyzer:all` and `openspec validate --strict` passed. After the linear magnitude and the 10,000-line test, `bazel test //libs/algorithm/... //python/lsfm_analyzer:all`, `test-browser` (90 passed), `lint`, `format-check-py`, `format-check-cpp`, `typecheck-py`, `hollow-tests-check` and `openspec validate --strict` passed. A changed setting drops the history before the detection does, so what is repeatable is taken from whatever drops it. A `repeat_steps` stopped by a tool is answered with an error after lines changed, so a view reads `lines` again. `bazel test //python/lsfm_analyzer:all` passed. `test-browser` has two failures until the page places the built-in tools: its Tools tab lists them

## 3. WP-003 The page runs them and compares

Depends: WP-002
Covers: A change is compared with before; Built-in tools and repeating are offered

- [x] 3.1 Show the built-in tools in the Lines tab, the lines before the last step and a repeat button
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- new tests fail today because the page has none of the three
  - Change: `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/tests/test_browser.py`, `python/lsfm_analyzer/README.md`, `docs/internal/backlog.md`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
  - Outcome: the tools of the tab `lines` are closed forms in the tab `Lines` (test id `line-tool`); `Show before` draws the earlier lines in cyan under the current ones; `Repeat N steps` follows `repeatable`, so it goes after a repetition and is back when that is undone. A detection asks `steps` after `detect`; a failed `repeat_steps` reads the lines again. `test_tools.py` got one assertion that `hollow-tests-check` asked for. `web-check`, `test-browser` (90 passed), `lint`, `format-check-py`, `typecheck-py`, `hollow-tests-check` and `bazel test //python/lsfm_analyzer:all` passed
