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
  - Outcome: the pairwise characterization passed on the unchanged loop and on the grid; the side test failed before the rule. 10,000 random lines, optimized build: 8.4 s before and 0.25 s after over 1000 x 1000 px, 4.9 s and 0.03 s over 4000 x 4000 px, with the same end points. `BUILD.bazel` needed no change, the test glob finds the new file. A review found that the grid dropped a column of cells when rounding made one end reach four; the two tests added for it failed, then passed with room for four. `bazel test //libs/algorithm/...` (8 of 8) and `format-check-cpp` passed

## 2. WP-002 The session optimizes, joins and filters

Depends: WP-001
Covers: Line positions are optimized; Broken lines are joined; Lines are filtered by significance; The lines before a step are kept; Tool steps are repeated

- [ ] 2.1 Offer the three built-in tools on a session
  - Test: `python/lsfm_analyzer/tests/test_tools.py` -- fails today because the tools do not exist
  - Change: `python/lsfm_analyzer/tools.py`, `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/BUILD.bazel`, `python/lsfm_analyzer/tests/test_tools.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:all`
- [ ] 2.2 Answer the lines before the last step and repeat tool steps
  - Test: `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/tests/test_protocol.py` -- fail today because both are unknown
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/protocol.py`, `python/lsfm_analyzer/widget.py`, `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/tests/test_protocol.py`, `python/lsfm_analyzer/tests/test_widget.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:all`

## 3. WP-003 The page runs them and compares

Depends: WP-002
Covers: A change is compared with before; Built-in tools and repeating are offered

- [ ] 3.1 Show the built-in tools in the Lines tab, the lines before the last step and a repeat button
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- new tests fail today because the page has none of the three
  - Change: `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/tests/test_browser.py`, `python/lsfm_analyzer/README.md`, `docs/internal/backlog.md`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
