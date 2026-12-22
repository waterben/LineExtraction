# Tasks

## 1. WP-001 Measure and tune LsdHoughP again

Depends: none

- [ ] 1.1 Search the edge thresholds and low vote thresholds of `LsdHoughP`, and store the presets found
  - Test: none -- the change is a search range and measured data; the check is a run of the committed tool that gives the same scores
  - Change: `evaluation/python/tools/optimize_presets.py`, `resources/presets/lsd_presets.json`, `apps/line_analyzer/README.md`
  - Validate: `bazel test //libs/algorithm/...`, `bazel run -c opt //evaluation/python:optimize_presets` on York Urban for `LsdHoughP`
- [ ] 1.2 Measure the detector statistics again and record how
  - Test: none -- measured data; the check is that detectors whose code did not change keep their recorded scores
  - Change: `evaluation/python/results.md`, `docs/internal/backlog.md`
  - Validate: `bazel run -c opt //evaluation/python:detector_statistics` on York Urban and on 50 Wireframe photos
