# Review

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
