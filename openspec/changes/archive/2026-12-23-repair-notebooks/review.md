# Review

## 2026-12-23 -- openspec-verify -- 9742945 -- no CRITICAL, no WARNING, four SUGGESTION

Mode `delta`, against 95cc16a. Since then only `decisions.md`, `proposal.md` and `review.md` of
this change moved. All seven tasks are ticked, no `Deferred:` line is left, and no decision is
open or parked. The change is ready to archive.

The four WARNINGs of the first pass are dropped: `proposal.md` now says which depth counts as
the scene's, and D-001 to D-003 are `accepted`. The detector fix that D-003 relies on is pull
request 110, still open, so tutorial 3 rightly leaves `synthetic_simple.png` out for now.

- **SUGGESTION** `proposal.md:63-66`, new: the reason given for the 11 % holds for the true depth
  at the lines, not for the median of all pixels. Measured again: the rebuilt lines have a median
  of 1150, the true depth at the same lines about 1283, all rendered pixels about 1016. The
  painted patterns pull the lines toward the pixels' median, so without them that gap would grow.
  Drop the reason for the pixels: `openspec-update`.
- **SUGGESTION** `proposal.md:63-66`, new: the comparison that counts was chosen after the
  measurement, and it is the one of the three that stays within the 10 %. The text gives the
  other two, but no entry in `decisions.md` covers the choice, so D-001 to D-003 being accepted
  does not. Name it in the pull request's body.
- **SUGGESTION** carried forward from 95cc16a: `demo_stereo_reconstruction.ipynb`, cell 5, leaves
  a temporary directory with two images behind on every run.
- **SUGGESTION** carried forward from 95cc16a: `libs/eval/python/README.md:262,352,353` takes
  `LsdFGioi` and `LsdEDLZ` from `le_lsd`. It was wrong before this change.

Documents: the lister ran against `origin/main` 9937f26 with the proposal's terms.
`docs/JUPYTER.md` and `docs/internal/backlog.md` are updated. In the unchanged ones, the passages
on the notebooks, the datasets and the contrib modules are still accurate.

Checks: `openspec validate --strict`, `task-format-check` and the decision log's check pass. The
cells of the stereo demo up to its Rerun part ran again on this tree: 47 lines kept, 18 of them
off by 10 % or more. No task's check had to run again, because no path of a `Change:` line moved.
Reused, not run here: the run of all 14 notebooks on a trial merge with 9937f26, and the CI gate
on db9ce2c. `make check` was not run: no cause for it. Left to CI: the gate on this commit and on
the merge with the ten commits of `main` the branch lacks; they merge without a conflict.

## 2026-12-22 -- openspec-verify -- 95cc16a -- no CRITICAL, four WARNING, two SUGGESTION

Mode `first`: no earlier pass, so everything was checked. All seven tasks are ticked, no
`Deferred:` line is left, and no section of the nine notebooks is gone. The change is not
ready to archive while D-001 to D-003 are open.

- **WARNING** `proposal.md`, Question: the answer on the stereo depth depends on what "the
  scene's" median means. The rebuilt lines have a median of 1150. That is 4 % off the distance
  to the church's center (1200, the comparison in task 2.3) and 7 % off the median depth of the
  church's visible pixels (1073), but 11 % off the median over all rendered pixels (1034).
  Against the true depth at the same 47 lines it is 1140 to 1285, also 11 %. The limit is
  10 %, so say which comparison counts and record it: `openspec-update`, together with D-001.
- **WARNING** D-001, the painted patterns of the rendered pair, is open:
  `openspec-walkthrough`. Measured again here: 18 of 47 lines are off by 10 % or more.
- **WARNING** D-002, the merge threshold on the rendered pair, is open: `openspec-walkthrough`.
- **WARNING** D-003, the memory error of `LsdEDLZ`, is open: `openspec-walkthrough`. With
  glibc's heap check on, the detector aborts on `synthetic_simple.png` and runs clean 20 times
  each on `windmill.jpg`, `office.png`, `synthetic_challenge.png` and tutorial 2's drawn image.
- **SUGGESTION** `demo_stereo_reconstruction.ipynb`, cell 5: `tempfile.mkdtemp` leaves a
  directory with two images behind on every run.
- **SUGGESTION** `libs/eval/python/README.md:262,352,353` still takes `LsdFGioi` and `LsdEDLZ`
  from `le_lsd`. It was wrong before this change, and the document lister does not name it.

Documents: `docs/JUPYTER.md` and `docs/internal/backlog.md` are updated. The unchanged ones that
the lister names for the notebooks, the datasets and the contrib modules are still accurate.

Checks: `openspec validate --strict`, `task-format-check`, `project-check`, `lint-py` and
`format-check-notebooks` pass. The seven notebooks `demo_stereo_reconstruction`,
`demo_rerun_lsd` and tutorials 1, 2, 3, 4 and 7 ran again without an error; for the other
seven the recorded run of all 14 on this tree is reused. `make check` was not run: no
cause for it. Left to CI: the rest of the gate, and the notebooks together with the three
commits of `main` the branch lacks, which merge without a conflict.

## 2026-12-22 -- fresh-context reviewer (task loop) -- a4c32129194b9afa1ab428c76d9abe0aac1eef62.. -- WP-002 Repair the notebooks that need a download

Four `fix` and three `decide` findings. The `fix` findings are fixed in this commit, the
`decide` findings are decided in `decisions.md`.

- **decide** `demo_stereo_reconstruction.ipynb`: 18 of the 47 rebuilt lines are off in depth
  by 10 % or more, because the renderer paints its patterns in image space, and the
  reprojection error hides it. D-001.
- **fix** `demo_stereo_reconstruction.ipynb`, cell 5: the nearest point is 6.05 units away,
  not 8, so `ndisp` was too small. It is 167 now.
- **decide** `demo_stereo_reconstruction.ipynb`: the merge step removes nothing on the
  rendered pair, against the text. D-002.
- **fix** `docs/JUPYTER.md`: the rows of tutorials 2 and 3 did not name `le_lsd_contrib`.
- **fix** `tutorial_1_fundamentals.ipynb`, cell 4: `resources/README.md` gives no source for
  the noise images. The text says so only of the other two datasets now.
- **decide** `LsdEDLZ` writes past an array on `synthetic_simple.png`, and the backlog does
  not say so. D-003.
- **fix** `demo_stereo_reconstruction.ipynb`, cell 13: a leftover sign in the branch for a
  failed SIFT run.

## 2026-12-22 -- fresh-context reviewer (task loop) -- c226bef70f6afd9139f7f2dc11c36466f1d52220.. -- WP-001 Repair the notebooks with outdated calls

Four `fix` findings, no `decide` finding. All four are fixed in this commit.

- **fix** `intro_line_extraction_overview.ipynb`, section 16: it still said that `lfd`
  has no Python bindings, against the note at the top. It names `le_lfd` now.
- **fix** `tutorial_7_3d_geometry.ipynb`: the text still listed `cayley()` as a method
  in two places. It is a property in both now.
- **fix** `tutorial_4_algorithm.ipynb`, section 10: `PrecisionOptimize` takes `int32` as
  well as `float32`. Confirmed by a run, and the text says so.
- **fix** `tutorial_5_advanced_filters.ipynb`, exercise: it did not say to cut the RCMG
  margin off before normalizing. It does now.
