# Review

## 2026-12-28 -- fresh-context reviewer (task loop) -- e4030fd6.. -- WP-002 Move the reports into the structure

Ten `fix` findings, all fixed. The three moved reports lost no figure and no caveat.

- `docs/since-the-thesis.md` listed the stereo reconstruction as changed, although the
  release has none; it left out the thresholds of the quadrature sources, the
  direction of `LsdEP` lines, the border fault of `LsdCP` and the interpolation
  outside the image; and it described `LsdLdES` like a detector that worked before.
- The concept of the line detectors left out the four without presets, and named the
  wrong origin for the code of `LsdEDLZ`.
- The concept of the line descriptors said that every detector directs its lines
  by contrast, which the Hough detectors do not, and that LBD reads the border
  differently now, which it does not.
- The report on the descriptors carried a caveat that does not hold for it, and two
  sentences that contradict its own table of the band sweep.
- The last task had no record of its result.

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
