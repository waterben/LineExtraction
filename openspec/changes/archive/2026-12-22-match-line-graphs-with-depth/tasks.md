# Tasks

## 1. WP-001 Give LsdCC and LsdCP one support range per segment

Depends: none
Touches: `libs/lsd/`, `docs/internal/backlog.md`

- [x] 1.1 Every segment of both detectors has the points it was fitted to, and the chains it was split from
  - Test: `libs/lsd/tests/test_lsd_support.cpp::LsdSupport.EverySegmentRunsFromTheFirstToTheLastOfItsSupport` -- fails today because `LsdCC` returns the chains and `LsdCP` does not compile
  - Change: `libs/lsd/include/lsd/lsd_cc_base.hpp`, `libs/lsd/include/lsd/lsd_cc.hpp`, `libs/lsd/include/lsd/lsd_cp.hpp`, `libs/lsd/tests/test_lsd_support.cpp`, `libs/lsd/README.md`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/lsd:all`
- [x] 1.2 A graph built in Python from either detector knows the chain of each segment
  - Test: `libs/lsd/python/tests/test_le_lsd.py::TestLineGraph` -- fails today because the binding builds from their base class
  - Change: `libs/lsd/python/src/line_graph_binding.cpp`, `libs/lsd/python/tests/test_le_lsd.py`
  - Validate: `bazel test //libs/lsd/python:all`

## 2. WP-002 Fetch ETH3D scenes with their depth

Depends: none
Touches: `tools/scripts/`, `resources/`

- [x] 2.1 Depth of the original photos is brought to the undistorted ones, and photos that see the same points are listed
  - Test: `tools/scripts/tests/test_convert_eth3d.py::test_converts_a_scene` -- fails today because no such converter exists
  - Change: `tools/scripts/convert_eth3d.py`, `tools/scripts/__init__.py`, `tools/scripts/tests/__init__.py`, `tools/scripts/tests/test_convert_eth3d.py`
  - Validate: `uv run pytest tools/scripts/tests/test_convert_eth3d.py`
- [x] 2.2 One command downloads, checks and converts a scene with its depth
  - Test: none -- it downloads data that never enters the repository; what it converts is tested by 2.1
  - Change: `tools/scripts/setup_eth3d.sh`, `resources/README.md`, `resources/datasets/BUILD.bazel`
  - Validate: `shellcheck -x tools/scripts/setup_eth3d.sh`, `./tools/scripts/setup_eth3d.sh --scenes pipes --depth`

## 3. WP-003 Score graph matching on photos with depth

Depends: WP-002
Touches: `python/lsfm/synthetic/`, `evaluation/python/`, `libs/lfd/README.md`, `docs/internal/backlog.md`

- [x] 3.1 Segments of one image are found in another by its depth and pose, hidden ones told from unknown ones
  - Test: `python/lsfm/synthetic/tests/test_depth_transfer.py::TestTransferSegments` -- fails today because no such function exists
  - Change: `python/lsfm/synthetic/depth_transfer.py`, `python/lsfm/synthetic/__init__.py`, `python/lsfm/synthetic/BUILD.bazel`, `python/lsfm/synthetic/tests/test_depth_transfer.py`
  - Validate: `bazel test //python/lsfm/synthetic:test_depth_transfer`
- [x] 3.2 One command scores the four ways to match on ETH3D, and the report answers both questions
  - Test: none -- a command over downloaded photos that never enter the repository; what it computes is tested by 3.1
  - Change: `evaluation/python/tools/line_graph_benchmark.py`, `evaluation/python/BUILD.bazel`, `evaluation/python/README.md`, `evaluation/python/reports/line_graph_report.md`, `libs/lfd/README.md`, `docs/internal/backlog.md`
  - Validate: `bazel run -c opt //evaluation/python:line_graph_benchmark -- --jobs 4`
  - Outcome: matching graphs beats LBD alone on ETH3D, 0.251 to 0.483, at every level. The descriptor is not shown to help: +0.006, four scenes of eight up. The benchmark ran from an optimized build made just before the last edits, which changed no code it uses. The figures of HPatches and the rendered views are those of the report before.
