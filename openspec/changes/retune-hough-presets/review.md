# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- 25ac14c.. -- WP-001 Measure and tune LsdHoughP again

- `fix` `evaluation/python/results.md`: adaptive parameters win for 6 of 9 detectors on Wireframe, not 7. Fixed.
- `fix` same file: LsdFGioi scores lower with adaptive parameters than with its defaults, and the counts of LsdFBW and LsdFGioi hardly change. Both statements are older than this change. Fixed.
- `fix` `proposal.md`: the stored "accurate" preset scores 0.098, the search 0.097, because the tool rounds the parameters afterwards. Fixed: says so.
- `fix` `libs/lsd/README.md`, `libs/algorithm/README.md`: a wrong speed rating and wrong parameter names of `LsdHoughP`. Fixed.
- `kept` `evaluation/python/results.md`: a few last digits differ by one from the unrounded values, since the tool rounds to 4 digits before it prints 3. The tables stay what the tool prints.

The reviewer compared all 54 rows with the raw data, scored every preset again and found the numbers above right.
