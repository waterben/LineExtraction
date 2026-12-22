# Review

## 2026-12-22 -- openspec-verify -- d43c5ed -- first pass: 0 CRITICAL, 0 WARNING, 0 SUGGESTION

Mode `first` (0 earlier passes), against `origin/main` 12e6d20, which the branch contains. Read by the run itself; the work package had a fresh reviewer.

- **Completeness:** both tasks are ticked, with their outcome. There is no `decisions.md`.
- **Question:** the proposal answers it for each preset, on the photos of the search and on others, and says why "fast" stays.
- **Documents:** those the proposal names are changed, the finished backlog item is gone. No other listed document states a score, a range or a threshold this change moves.
- **Run on this content, passed:** the Bazel tests of `libs/algorithm`, which load the presets file (`evaluation/python` has no tests); ruff, the Python format, the spelling and the repository contract checks.
- **Left to CI:** `make check` as a whole.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 25ac14c.. -- WP-001 Measure and tune LsdHoughP again

- `fix` `evaluation/python/results.md`: adaptive parameters win for 6 of 9 detectors on Wireframe, not 7. Fixed.
- `fix` same file: LsdFGioi scores lower with adaptive parameters than with its defaults, and the counts of LsdFBW and LsdFGioi hardly change. Both statements are older than this change. Fixed.
- `fix` `proposal.md`: the stored "accurate" preset scores 0.098, the search 0.097, because the tool rounds the parameters afterwards. Fixed: says so.
- `fix` `libs/lsd/README.md`, `libs/algorithm/README.md`: a wrong speed rating and wrong parameter names of `LsdHoughP`. Fixed.
- `kept` `evaluation/python/results.md`: a few last digits differ by one from the unrounded values, since the tool rounds to 4 digits before it prints 3. The tables stay what the tool prints.

The reviewer compared all 54 rows with the raw data, scored every preset again and found the numbers above right.
