# Tasks

## 1. WP-001 Correct what the documentation says wrongly

Depends: none

- [x] 1.1 The LSD library README sends the reader to the measured detector scores instead of rating detectors itself
  - Test: none -- prose; the link is checked by the documentation checks
  - Change: `libs/lsd/README.md`
  - Validate: `python3 -m tools.ci.targets run docs-pages-check`
  - Outcome: `python3 -m tools.ci.targets run docs-pages-check` passed; `python3 -m tools.ci.targets run lint-spell` passed. The ratings, the performance table and the unmeasured speed and memory claims are gone. The EDLines speed example set its scan interval and anchor threshold the wrong way round; its replacement was compiled and run from a temporary package with `bazel run //zz_wp001_scratch:edges` (exit 0), since removed.
- [x] 1.2 LsdFGioi is named as the LSD of Grompone von Gioi, Jakubowicz, Morel and Randall everywhere
  - Test: none -- names and comments only, no behavior
  - Change: `libs/lsd/README.md`, `libs/lsd/include/lsd/lsd_fgioi.hpp`, `libs/lsd/python/README.md`, `libs/lsd/python/src/lsd_contrib_binding.cpp`, `libs/lsd/python/src/lsd_contrib_binding.hpp`, `examples/lsd/python/lsd_demo.py`, `examples/lsd/python/rerun_lsd_demo.py`, `examples/notebooks/tutorial_2_pipelines.ipynb`
  - Validate: `bazel test //libs/lsd/python:all`
  - Outcome: `bazel test //libs/lsd/python:all` passed, 3 of 3; `python3 -m tools.ci.targets run <t>` passed for `format-check-cpp`, `format-check-py`, `format-check-notebooks` and `lint-py`; `uv run python -m tools.cpp.doc_comments libs/lsd/include/lsd/lsd_fgioi.hpp` passed (the full `doc-check-cpp` was stopped after 10 minutes); `git grep -nI "PLSD\|Probabilistic LSD\|Fusion of\|Global and [Ll]ocal\|global and local\|di Gioi" -- . ':!openspec' ':!docs/internal'` finds nothing. After the review, the test comment "Fast Gioi" was corrected too; `git grep -n "Fast Gioi" -- libs` finds nothing.
- [x] 1.3 The lfd configuration example calls options that exist, the edge README names MIT and the main README names Bazel alone
  - Test: none -- prose and one README example, compiled once outside the tree
  - Change: `libs/lfd/README.md`, `libs/edge/README.md`, `README.md`
  - Validate: `python3 -m tools.ci.targets run docs-pages-check`
  - Outcome: `python3 -m tools.ci.targets run docs-pages-check` passed. The README's Type Support and Configuration snippets were compiled as written in a temporary package, `bazel build //zz_wp001_scratch:types //zz_wp001_scratch:config` then `bazel run` of each (exit 0, every option reads back as set), since removed. The old Type Support snippet did not compile: `FeatureDescriptorLBD` and `GenericDescriptor` do not exist.

## 2. WP-002 Describe the classes and detectors that had no description

Depends: WP-001

- [x] 2.1 LsdCC, LsdCP, LsdFBW, LsdEL and LsdEP each have a section with parameters and an example
  - Test: none -- prose; each example is compiled and run once outside the tree
  - Change: `libs/lsd/README.md`
  - Validate: `python3 -m tools.ci.targets run docs-pages-check`
  - Outcome: `python3 -m tools.ci.targets run docs-pages-check` and `lint-spell` passed. The `cpp` blocks of the five new sections were extracted from the README, compiled in a temporary package with `bazel build //zz_wp002_scratch/...` and run on `resources/windmill.jpg` (exit 0, each finds segments), since removed. Names and defaults were read from `values()`. The comparison table's `LsdFBW` row now says region growing; a `LsdHough`/`LsdLdES` example for 2.3 was checked in the same build. `bazel test //libs/lsd/python:all` passed, 3 of 3.
- [x] 2.2 LineUncertainty, MultiviewStereo and fit_line_segments are described with an example
  - Test: none -- prose; each example is compiled or run once outside the tree
  - Change: `libs/lsd/README.md`, `libs/geometry/README.md`, `libs/lsd/python/README.md`
  - Validate: `python3 -m tools.ci.targets run docs-pages-check`
  - Outcome: `python3 -m tools.ci.targets run docs-pages-check` and `lint-spell` passed. The `LineUncertainty` and `MultiviewStereo` examples were compiled from the READMEs and run in a temporary package (exit 0; the triangulation returns (-1,-1,5) to (1,1,5) as its comment says), since removed. The `fit_line_segments` example ran with `uv run python` after `bindings-env` and prints the four sides. Probes confirmed the stated limits: a degenerate track gives a non-empty result, and corner-only contours give no segment.
- [x] 2.3 LsdEDTA and LsdLdES have a description of how to use them
  - Test: none -- prose; the LsdLdES example is compiled and run once outside the tree
  - Change: `libs/lsd/README.md`
  - Validate: `python3 -m tools.ci.targets run docs-pages-check`
  - Outcome: `python3 -m tools.ci.targets run docs-pages-check` passed. The `LsdLdES` example compiled and ran in the temporary package (exit 0). A program using `LsdEDTA` was built there and fails to link with `undefined symbol: DetectLinesByED`, as the README says; the package is removed.

## 3. WP-003 Document the Python package lsfm

Depends: none

- [x] 3.1 python/lsfm has a README for its reconstruction, synthetic scenes, test data and notebook helpers
  - Test: none -- prose; each example is run once outside the tree
  - Change: `python/lsfm/README.md`, `README.md`
  - Validate: `python3 -m tools.ci.targets run docs-pages-check`
  - Outcome: `python3 -m tools.ci.targets run <t>` passed for `docs-pages-check`, `lint-spell`, `lint` and `proposals-check`. The five `python` blocks were extracted from the README and run with `uv run python` from a scratch directory outside the tree (exit 0), with `resources/` and the checkout markers linked there for the data and notebook blocks; the import and synthetic/reconstruction blocks also ran against the built `lsfm` wheel in a fresh environment (exit 0). The wheel's file list includes `lsfm/synthetic/` and `lsfm/notebook.py`. `bazel test //python/lsfm:all //python/lsfm/synthetic:all` passed, 13 of 13.

## 4. WP-004 Show what is new in notebooks

Depends: none

- [x] 4.1 le_imgproc computes the color Sobel gradient of a three-channel image
  - Test: `libs/imgproc/python/tests/test_le_imgproc.py::test_color_sobel_finds_an_edge_of_equal_brightness` -- fails today because no binding exists
  - Change: `libs/imgproc/python/src/filter_binding.cpp`, `libs/imgproc/python/tests/test_le_imgproc.py`, `libs/imgproc/python/README.md`
  - Validate: `bazel test //libs/imgproc/python:all`
  - Outcome: `bazel test //libs/imgproc/python:all` passed, 4 of 4; `bindings-env` built the extensions; `format-check-cpp`, `format-check-py`, `lint-py` and `typecheck-py` passed, and `python3 -m tools.cpp.clang_tidy --files` on the two changed `.cpp` files found nothing. The class is `ColorSobelGradient`, the color derivative in a `DerivativeGradient` as `SobelGradient` is, in all four type presets; the README snippet ran.
- [x] 4.2 A notebook matches the lines of two views by their line graphs
  - Test: none -- the notebook run is its test
  - Change: `examples/notebooks/demo_whats_new.ipynb`
  - Validate: `uv run python -m tools.notebooks.execute examples/notebooks/demo_whats_new.ipynb`
  - Outcome: `uv run python -m tools.notebooks.execute examples/notebooks/demo_whats_new.ipynb` passed. On the office photo and a warp of it by a known homography, LBD alone gave 84 right of 108 matches, the line graph alone 98 of 129 and both together 108 of 134, with 14 matched junctions; the figure shows the matches.
- [x] 4.3 The notebook scores detectors by shared length, tests lines against chance and shows the color gradient
  - Test: none -- the notebook run is its test
  - Change: `examples/notebooks/demo_whats_new.ipynb`, `examples/README.md`, `docs/JUPYTER.md`, `README.md`, `docs/since-the-thesis.md`
  - Validate: `uv run python -m tools.notebooks.execute examples/notebooks/demo_whats_new.ipynb`
  - Outcome: The same notebook run passed, as did that of `tutorial_2_pipelines.ipynb`; `format-check-notebooks`, `lint-py`, `lint-spell` and `docs-pages-check` passed, and the relative links of the notebook and the added lines resolve. On the drawn image with noise, `LsdEL` has coverage F1 0.17 with 3949 lines and 0.97 with the 26 the orientation test keeps; on noise alone that test keeps none of six detectors' lines; the color Sobel magnitude is 215 and 186 on two shapes where the gray one is 0. The figures were looked at and show this.
- [x] 4.4 The seven finished items are gone from the backlog
  - Test: none -- the backlog is a list of open work
  - Change: `docs/internal/backlog.md`
  - Validate: `python3 -m tools.ci.targets run docs-pages-check`
  - Outcome: `python3 -m tools.ci.targets run docs-pages-check` passed. The seven bullets are removed; the three other bullets under "Text" stay, and no other tracked document links to or counts the removed ones.
