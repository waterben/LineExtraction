# Review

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
