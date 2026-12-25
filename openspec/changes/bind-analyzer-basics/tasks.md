# Tasks

## 1. WP-001 Detect without blocking Python

Depends: none
Touches: `libs/lsd/include/lsd/`, `libs/lsd/tests/`, `libs/lsd/python/`

- [ ] 1.1 Two threads can ask for the image data descriptors at the same time
  - Test: `libs/lsd/tests/test_lsd_threads.cpp::LsdThreads.DescriptorsAreBuiltOnce` -- fails today under ThreadSanitizer, because the first callers fill a shared table without a guard
  - Change: `libs/lsd/include/lsd/ld_base.hpp`, `libs/lsd/include/lsd/lsd_cc_base.hpp`, `libs/lsd/include/lsd/lsd_burns.hpp`, `libs/lsd/include/lsd/lsd_el.hpp`, `libs/lsd/include/lsd/lsd_ep.hpp`, `libs/lsd/include/lsd/lsd_fbw.hpp`, `libs/lsd/include/lsd/lsd_hcv.hpp`, `libs/lsd/include/lsd/lsd_ld.hpp`, `libs/lsd/include/lsd/lsd_edlz.hpp`, `libs/lsd/tests/test_lsd_threads.cpp`
  - Validate: `bazel test --config=tsan //libs/lsd:test_lsd_threads`, `bazel test //libs/lsd/...`
- [ ] 1.2 Detectors in two threads find the same lines as in one
  - Test: `libs/lsd/tests/test_lsd_threads.cpp::LsdThreads.EachDetectorMatchesItsSerialResult` -- will pass on arrival once 1.1 landed, unless another shared state exists; sharing one detector between the threads makes ThreadSanitizer report it
  - Change: `libs/lsd/tests/test_lsd_threads.cpp`
  - Validate: `bazel test --config=tsan //libs/lsd:test_lsd_threads`
- [ ] 1.3 Another Python thread keeps running while a detector works
  - Test: `libs/lsd/python/tests/test_le_lsd.py::TestThreads::test_detect_lets_other_threads_run` -- fails today because `detect` keeps the global lock
  - Change: `libs/lsd/python/src/lsd_binding.cpp`, `libs/lsd/python/README.md`, `libs/lsd/python/tests/test_le_lsd.py`
  - Validate: `bazel test //libs/lsd/python:all`
- [ ] 1.4 A detector written in Python still works through the base class
  - Test: `libs/lsd/python/tests/test_le_lsd.py::TestThreads::test_python_detector_overrides_detect` -- will pass on arrival, because the override takes the lock itself; calling into Python without it crashes the test
  - Change: `libs/lsd/python/tests/test_le_lsd.py`
  - Validate: `bazel test //libs/lsd/python:all`

## 2. WP-002 Describe parameters

Depends: none
Touches: `libs/imgproc/python/`, `libs/lsd/python/README.md`, `libs/lsd/python/src/lsd_binding.cpp`, `libs/lsd/python/tests/test_le_lsd.py`

- [ ] 2.1 A value tells its type and converts to a plain Python value
  - Test: `libs/imgproc/python/tests/test_le_imgproc.py::TestValue::test_type_and_python_value` -- fails today because `Value` has neither property
  - Change: `libs/imgproc/python/src/filter_binding.cpp`, `libs/imgproc/python/README.md`, `libs/imgproc/python/tests/test_le_imgproc.py`
  - Validate: `bazel test //libs/imgproc/python:all`
- [ ] 2.2 Every parameter comes with its description
  - Test: `libs/imgproc/python/tests/test_le_imgproc.py::TestValueManager::test_descriptions` -- fails today because the binding drops the text
  - Change: `libs/imgproc/python/src/filter_binding.cpp`, `libs/imgproc/python/README.md`, `libs/imgproc/python/tests/test_le_imgproc.py`
  - Validate: `bazel test //libs/imgproc/python:all`
- [ ] 2.3 The documented parameter names of the detectors exist
  - Test: `libs/lsd/python/tests/test_le_lsd.py::TestValueManager::test_documented_names_exist` -- fails today because docstrings name `nfa_log_eps`, `split_min_len`, `edge_pat_tol` and `burns_partitions`
  - Change: `libs/lsd/python/src/lsd_binding.cpp`, `libs/lsd/python/README.md`, `libs/lsd/python/tests/test_le_lsd.py`
  - Validate: `bazel test //libs/lsd/python:all`

## 3. WP-003 Hand over lines and maps as arrays

Depends: WP-001, WP-002
Touches: `libs/edge/`, `libs/lsd/include/lsd/`, `libs/lsd/tests/`, `libs/lsd/python/`

- [ ] 3.1 All lines of a detection arrive as one array
  - Test: `libs/lsd/python/tests/test_le_lsd.py::TestArrays::test_line_segments_array_matches_segments` -- fails today because no such method exists
  - Change: `libs/lsd/python/src/lsd_binding.cpp`, `libs/lsd/python/README.md`, `libs/lsd/python/tests/test_le_lsd.py`
  - Validate: `bazel test //libs/lsd/python:all`
- [ ] 3.2 A function labels each pixel with its edge segment
  - Test: `libs/edge/tests/test_segment_map.cpp::SegmentMap.LabelsEachPixelWithItsSegment` -- fails today because the function does not exist
  - Change: `libs/edge/include/edge/segment_map.hpp`, `libs/edge/tests/test_segment_map.cpp`, `libs/edge/README.md`
  - Validate: `bazel test //libs/edge:test_segment_map`
- [ ] 3.3 The edge linking and pattern detectors return their maps
  - Test: `libs/lsd/python/tests/test_le_lsd.py::TestArrays::test_segment_and_pattern_maps` -- fails today because the detectors have no such methods
  - Change: `libs/lsd/python/src/lsd_binding.cpp`, `libs/lsd/python/README.md`, `libs/lsd/python/tests/test_le_lsd.py`
  - Validate: `bazel test //libs/lsd/python:all`
- [ ] 3.4 Asking for one layer computes only that layer
  - Test: `libs/lsd/tests/test_lsd_implementations.cpp::LSDTest.NamedLayerLeavesDirectionUncomputed` -- fails today because `imageData(name)` builds every layer; it also compares each layer read by name with the one in the list
  - Change: `libs/lsd/include/lsd/ld_base.hpp`, `libs/lsd/include/lsd/lsd_el.hpp`, `libs/lsd/include/lsd/lsd_ep.hpp`, `libs/lsd/include/lsd/lsd_hcv.hpp`, `libs/lsd/tests/test_lsd_implementations.cpp`
  - Validate: `bazel test //libs/lsd/...`
- [ ] 3.5 Another Python thread keeps running while a layer is computed
  - Test: `libs/lsd/python/tests/test_le_lsd.py::TestThreads::test_layer_lets_other_threads_run` -- fails today because `image_data_by_name` keeps the global lock
  - Change: `libs/lsd/python/src/lsd_binding.cpp`, `libs/lsd/python/README.md`, `libs/lsd/python/tests/test_le_lsd.py`
  - Validate: `bazel test //libs/lsd/python:all`

## 4. WP-004 Sample the profile of a line

Depends: none
Touches: `libs/geometry/python/`

- [ ] 4.1 The mean and deviation across a line come back per offset
  - Test: `libs/geometry/python/tests/test_le_geometry.py::TestLineProfile::test_ramp_gives_known_mean_and_deviation` -- fails today because no such function exists
  - Change: `libs/geometry/python/src/geometry_binding.cpp`, `libs/geometry/python/README.md`, `libs/geometry/python/tests/test_le_geometry.py`
  - Validate: `bazel test //libs/geometry/python:all`
- [ ] 4.2 The profile reads every layer type a detector returns, and a gap where the line leaves the image
  - Test: `libs/geometry/python/tests/test_le_geometry.py::TestLineProfile::test_layer_types_and_border` -- fails today because no such function exists
  - Change: `libs/geometry/python/src/geometry_binding.cpp`, `libs/geometry/python/tests/test_le_geometry.py`
  - Validate: `bazel test //libs/geometry/python:all`
