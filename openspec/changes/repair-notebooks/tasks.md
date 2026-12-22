# Tasks

## 1. WP-001 Repair the notebooks with outdated calls

Depends: none
Touches: `examples/notebooks/`, `tools/notebooks/not-run.txt`, `docs/JUPYTER.md`

- [ ] 1.1 The Rerun detector demo and the overview run with the detectors and gradients of the contrib modules
  - Test: `tools/notebooks/execute.py` on both notebooks -- fails today because `le_lsd` has no `LsdFGioi` and `le_imgproc` no `SusanGradient`
  - Change: `examples/notebooks/demo_rerun_lsd.ipynb`, `examples/notebooks/intro_line_extraction_overview.ipynb`, `tools/notebooks/not-run.txt`, `docs/JUPYTER.md`
  - Validate: `uv run python -m tools.notebooks.execute examples/notebooks/demo_rerun_lsd.ipynb examples/notebooks/intro_line_extraction_overview.ipynb`
- [ ] 1.2 The advanced filter tutorial runs with SUSAN and RCMG from `le_imgproc_contrib`
  - Test: `tools/notebooks/execute.py` on the notebook -- fails today because `le_imgproc` has none of the three classes
  - Change: `examples/notebooks/tutorial_5_advanced_filters.ipynb`, `tools/notebooks/not-run.txt`, `docs/JUPYTER.md`
  - Validate: `uv run python -m tools.notebooks.execute examples/notebooks/tutorial_5_advanced_filters.ipynb`
- [ ] 1.3 The algorithm tutorial lists the detector ids and refines lines on a 32-bit magnitude
  - Test: `tools/notebooks/execute.py` on the notebook -- fails today because it iterates a pybind11 enum type, and after that because `PrecisionOptimize` refuses a 64-bit magnitude
  - Change: `examples/notebooks/tutorial_4_algorithm.ipynb`, `tools/notebooks/not-run.txt`
  - Validate: `uv run python -m tools.notebooks.execute examples/notebooks/tutorial_4_algorithm.ipynb`
- [ ] 1.4 The 3D geometry tutorial reads the Cayley form as a property and logs to Rerun without a warning
  - Test: `tools/notebooks/execute.py` on the notebook -- fails today because `Line3.cayley` is a tuple, not a method
  - Change: `examples/notebooks/tutorial_7_3d_geometry.ipynb`, `tools/notebooks/not-run.txt`
  - Validate: `uv run python -m tools.notebooks.execute examples/notebooks/tutorial_7_3d_geometry.ipynb`

## 2. WP-002 Repair the notebooks that need a download

Depends: WP-001
Touches: `examples/notebooks/`, `tools/notebooks/not-run.txt`, `docs/JUPYTER.md`, `docs/internal/backlog.md`

- [ ] 2.1 Tutorial 1 runs without a dataset and says where a missing one would be shown
  - Test: `tools/notebooks/execute.py` on the notebook -- fails today because it plots an empty list of BSDS500 images
  - Change: `examples/notebooks/tutorial_1_fundamentals.ipynb`, `tools/notebooks/not-run.txt`
  - Validate: `uv run python -m tools.notebooks.execute examples/notebooks/tutorial_1_fundamentals.ipynb`
- [ ] 2.2 Tutorials 2 and 3 run on the images in `resources/`, on noise added to them, and with the contrib detectors
  - Test: `tools/notebooks/execute.py` on both notebooks -- fails today because one takes the first of no BSDS500 images and the other uses `le_lsd.LsdFGioi`
  - Change: `examples/notebooks/tutorial_2_pipelines.ipynb`, `examples/notebooks/tutorial_3_evaluation.ipynb`, `tools/notebooks/not-run.txt`
  - Validate: `uv run python -m tools.notebooks.execute examples/notebooks/tutorial_2_pipelines.ipynb examples/notebooks/tutorial_3_evaluation.ipynb`
- [ ] 2.3 The stereo demo reconstructs a rendered pair with known cameras, or a downloaded Middlebury scene the reader names
  - Test: `tools/notebooks/execute.py` on the notebook -- fails today because no Middlebury pair is there
  - Change: `examples/notebooks/demo_stereo_reconstruction.ipynb`, `tools/notebooks/not-run.txt`, `docs/JUPYTER.md`, `docs/internal/backlog.md`
  - Validate: `uv run python -m tools.notebooks.execute`
