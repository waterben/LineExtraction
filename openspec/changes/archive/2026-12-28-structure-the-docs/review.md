# Review

## 2026-12-28 -- openspec-verify -- 204fb0f1 -- 0 CRITICAL, 0 WARNING, 0 SUGGESTION

Mode `first`: the whole branch was checked, in the session that made it, on claude-opus-5-6.

- Completeness: all four tasks are ticked, with an `Outcome:` each. No decision was left open.
- Correctness: the change has no spec deltas. The tests the tasks name exist and pass.
- Question: answered. The three reports stand in the structure, both overviews are generated, and a concept without a report or a reason fails the check.
- Coherence: every document the Impact list names as stale is changed. The unchanged ones the lister names only link to changed files, or name the gate's files without listing its steps.
- `openspec validate --all --strict`, `task-format-check`, `docs-pages-check`, `project-check`, `adr-check`, `skill-refs-check`, `consent-check`, `proposals-check`, `hollow-tests-check`, `architecture-check` and the four `agents-check` scripts pass; so do `pytest` on `tools/quality`, `tools/ci` and `tools/agents`, `ruff`, `mypy --strict` on the new files, `codespell` and `yamllint` on what changed.
- Left to CI: the full gate, with the C++ suites, which nothing here touches.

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
