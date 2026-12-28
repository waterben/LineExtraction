# Tasks

## 1. WP-001 Detectors are compared on one image

Depends: none
Covers: A further session reads the same image; Several detectors are compared on one image; A comparison reports progress and ends on request; Lines are scored by the length they share with truth lines

- [x] 1.1 Open a further session on the same prepared image
  - Test: `python/lsfm_analyzer/tests/test_comparison.py` -- fails today because a session has no `fork`
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/tests/test_comparison.py`
  - Validate: `bazel test //python/lsfm_analyzer:test_comparison //python/lsfm_analyzer:test_session`
- [x] 1.2 Compare detectors with their lines, times and scores
  - Test: `python/lsfm_analyzer/tests/test_comparison.py` -- fails today because there is no `compare` and no `coverage`
  - Change: `python/lsfm_analyzer/comparison.py`, `python/lsfm_analyzer/__init__.py`, `python/lsfm_analyzer/BUILD.bazel`, `python/lsfm_analyzer/tests/test_wheel.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:test_comparison //python/lsfm_analyzer:test_wheel`

## 2. WP-002 Parameters are searched against ground truth

Depends: WP-001
Covers: Parameters are searched against ground truth; A search reports progress and ends on request; A refused configuration does not end a search; Search spaces have one source and bounds

- [x] 2.1 Read the preset optimizer's search spaces from one data file
  - Test: none -- the spaces are the same as before, which the existing optimizer tests run on
  - Change: `resources/presets/lsd_search_spaces.json`, `resources/BUILD.bazel`, `evaluation/python/tools/optimize_presets.py`, `evaluation/python/tests/test_el_variants.py`, `evaluation/python/BUILD.bazel`, `evaluation/python/README.md`
  - Validate: `bazel test //evaluation/python:all`
- [x] 2.2 Search a detector's parameters with progress and cancel
  - Test: `python/lsfm_analyzer/tests/test_parameter_search.py` -- fails today because there is no `search_parameters`
  - Change: `python/lsfm_analyzer/parameter_search.py`, `python/lsfm_analyzer/__init__.py`, `python/lsfm_analyzer/BUILD.bazel`, `python/lsfm_analyzer/tests/test_parameter_search.py`, `python/lsfm_analyzer/tests/test_wheel.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:all`
