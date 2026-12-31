# Review

Self-review of the whole change; no separate reviewer ran.

## Checks

- `python3 -m tools.ci.targets run test-browser`: 195 passed
- `bazel test //python/lsfm_analyzer:all`: passed
- `web-check`, `lint`, `format-check-py`, `typecheck-py`,
  `hollow-tests-check`, `adr-check`, `task-format-check`, `openspec-validate`,
  `skill-refs-check`: passed

## Coverage

| Requirement | Test |
| --- | --- |
| What a tool shows is drawn | `TestResults` in `test_browser.py` |
| A following tool runs by itself | `test_a_following_tool_follows_the_selection_and_the_lines` |

## Findings

None open. Fixed during the change: a plot of 100,000 points took 4.7 s as one
path, 100,000 marks made panning take 230 ms a frame, the axis ticks could loop
without end for a tiny range at a huge value, and an undo that leaves the lines
as they were kept results the session had dropped.
