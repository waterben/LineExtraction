# Tasks

## 1. WP-001 The library side of matching is usable from Python

Depends: none
Covers: Lines are matched by a chosen matcher

- [x] 1.1 Bind the pairwise line matcher
  - Test: `libs/lfd/python/tests/test_le_lfd.py` -- fails today because `le_lfd` has no `PairwiseLineMatcher`
  - Change: `libs/lfd/python/src/lfd_binding.cpp`, `libs/lfd/python/tests/test_le_lfd.py`, `libs/lfd/python/README.md`, `libs/lfd/README.md`
  - Validate: `bazel test //libs/lfd/python:all`
- [x] 1.2 Name each stereo match's left line by the match
  - Test: `python/lsfm/tests/test_reconstruction.py` -- fails today because a line without a candidate shifts every later match
  - Change: `python/lsfm/reconstruction.py`, `python/lsfm/tests/test_reconstruction.py`
  - Validate: `bazel test //python/lsfm/...`

## 2. WP-002 A pair of pictures is matched and reconstructed

Depends: WP-001
Covers: A pair holds a session for each picture; Lines are matched by a chosen matcher; Matches can be set by hand; 3D lines are made of matches and a calibration; Results follow the lines; Matches and 3D lines are written out

- [x] 2.1 Hold two sessions, match their lines and edit the matches
  - Test: `python/lsfm_analyzer/tests/test_pair.py` -- fails today because there is no `Pair`
  - Change: `python/lsfm_analyzer/pair.py`, `python/lsfm_analyzer/tools.py`, `python/lsfm_analyzer/__init__.py`, `python/lsfm_analyzer/BUILD.bazel`, `python/lsfm_analyzer/tests/test_pair.py`, `python/lsfm_analyzer/tests/test_wheel.py`
  - Validate: `bazel test //python/lsfm_analyzer:all`
- [x] 2.2 Make 3D lines of the matches with a calibration
  - Test: `python/lsfm_analyzer/tests/test_pair.py` -- fails today because there is no `Calibration`
  - Change: `python/lsfm_analyzer/pair.py`, `python/lsfm/data.py`, `python/lsfm_analyzer/tests/test_pair.py`
  - Validate: `bazel test //python/lsfm_analyzer:all //python/lsfm/...`

## 3. WP-003 The results are measured and documented

Depends: WP-002
Covers: A pair holds a session for each picture

- [x] 3.1 Score the matchers and 3D lines on Middlebury and document the pair
  - Test: none -- a report tool over data that is not in the repository
  - Change: `evaluation/python/tools/stereo_lines_report.py`, `docs/results/stereo-lines.md`, `docs/concepts/stereo-lines.md`, `evaluation/python/BUILD.bazel`, `evaluation/python/README.md`, `python/lsfm_analyzer/README.md`, `docs/adr/0108-analyzer-stereo-pair.md`, `docs/adr/README.md`
  - Validate: `bazel build -c opt //evaluation/python:stereo_lines_report`
