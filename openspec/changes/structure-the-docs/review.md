# Review

## 2026-12-28 -- fresh-context reviewer (task loop) -- f55cfcda.. -- WP-001 Check the concept and result pages

Five `fix` findings, all fixed:

- A field left blank counted as filled in and showed as `None` in the overview, so a
  blank `not_measured` passed for a reason.
- A date that is no day, such as 2026-02-30, ended the check with a traceback.
- One page that does not parse made the check blame the pages that name it, and
  `--write` dropped its row from the overview.
- An empty `reports` list beside a reason was refused, and a list in a text field was
  accepted.
- The links of `docs/since-the-thesis.md` were not checked.
