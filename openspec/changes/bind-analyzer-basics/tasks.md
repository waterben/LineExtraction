# Tasks

## 1. WP-001 Detect without blocking Python

Depends: none
Touches: `libs/lsd/include/lsd/`, `libs/lsd/tests/`, `libs/lsd/python/`

- [x] 1.1 Two threads can ask for the image data descriptors at the same time
  - Test: `libs/lsd/tests/test_lsd_threads.cpp::LsdThreads.DescriptorsAreBuiltOnce` -- fails today under ThreadSanitizer, because the first callers fill a shared table without a guard
  - Change: `libs/lsd/include/lsd/ld_base.hpp`, `libs/lsd/include/lsd/lsd_cc_base.hpp`, `libs/lsd/include/lsd/lsd_burns.hpp`, `libs/lsd/include/lsd/lsd_el.hpp`, `libs/lsd/include/lsd/lsd_ep.hpp`, `libs/lsd/include/lsd/lsd_fbw.hpp`, `libs/lsd/include/lsd/lsd_hcv.hpp`, `libs/lsd/include/lsd/lsd_ld.hpp`, `libs/lsd/include/lsd/lsd_edlz.hpp`, `libs/lsd/tests/test_lsd_threads.cpp`
  - Validate: `bazel test --config=tsan //libs/lsd:test_lsd_threads`, `bazel test //libs/lsd/...`
  - Outcome: every table is now an initialized `static const` (in `lsd_ld.hpp`
    built by a lambda); names, order and descriptions are unchanged.
    `bazel test --config=tsan //libs/lsd:test_lsd_threads`: passed.
    `bazel test //libs/lsd/...`: 12 of 12 passed. With the headers of `HEAD`
    put back for one run, the TSan command failed with a data race in
    `DescriptorsAreBuiltOnce` (`std::vector<DataDescriptorEntry>::_M_realloc_insert`).
    The test asserts that four detectors in four threads get one table with the
    expected number of layers, for the eight MIT tables. The table of
    `LsdEDLZ` is compiled by `//libs/lsd/...` but not raced by a test.
- [x] 1.2 Detectors in two threads find the same lines as in one
  - Test: `libs/lsd/tests/test_lsd_threads.cpp::LsdThreads.EachDetectorMatchesItsSerialResult` -- will pass on arrival once 1.1 landed, unless another shared state exists; sharing one detector between the threads makes ThreadSanitizer report it
  - Change: `libs/lsd/tests/test_lsd_threads.cpp`
  - Validate: `bazel test --config=tsan //libs/lsd:test_lsd_threads`
  - Outcome: passed on arrival, because 1.1 removed the shared state the
    detectors wrote and no other was found. `bazel test --config=tsan
    //libs/lsd:test_lsd_threads`: passed. Perturbation: with all threads calling
    `detectors[0]` instead of their own, the same command with
    `--test_filter='LsdThreads.EachDetector*'` failed with a data race in
    `cv::Mat::operator=`; the test was restored and passed again. It asserts
    that nine detector types, each thread with its own detector and image, find
    the lines one thread found before.
- [x] 1.3 Another Python thread keeps running while a detector works
  - Test: `libs/lsd/python/tests/test_le_lsd.py::TestThreads::test_detect_lets_other_threads_run` -- fails today because `detect` keeps the global lock
  - Change: `libs/lsd/python/src/lsd_binding.cpp`, `libs/lsd/python/README.md`, `libs/lsd/python/tests/test_le_lsd.py`
  - Validate: `bazel test //libs/lsd/python:all`
  - Outcome: the eight `detect` bindings of `le_lsd` release the global lock;
    FGioi and EDLZ bind their own `detect` and keep it.
    `bazel test //libs/lsd/python:all`: 2 of 2 passed; `test_le_lsd` with
    `--runs_per_test=20`: passed 20 times. With the binding of `HEAD` put back
    for one run, all eight new cases failed with 1 tick during 0.149 s to
    0.394 s of `detect`. The test asserts that a second Python thread ticks at
    least five times during one `detect` call, for each of the seven detectors
    and through `LsdBase.detect`.

## 2. WP-002 Describe parameters

Depends: none
Touches: `libs/imgproc/python/`, `libs/lsd/python/README.md`, `libs/lsd/python/src/lsd_binding.cpp`, `libs/lsd/python/tests/test_le_lsd.py`

- [x] 2.1 A value tells its type and converts to a plain Python value
  - Test: `libs/imgproc/python/tests/test_le_imgproc.py::TestValue::test_type_and_python_value` -- fails today because `Value` has neither property
  - Change: `libs/imgproc/python/src/filter_binding.cpp`, `libs/imgproc/python/README.md`, `libs/imgproc/python/tests/test_le_imgproc.py`
  - Validate: `bazel test //libs/imgproc/python:all`
  - Outcome: `Value` has the read-only properties `type_name` and `value`; the
    getters are unchanged. `bazel test //libs/imgproc/python:all`: 4 of 4
    passed. With the binding of `HEAD` put back for one run, all eight cases
    failed. The test asserts that `bool`, `int`, `float` and `str` values name
    their type and return a plain Python value of that type, and that neither
    property can be assigned. No Python call builds an unset value, so no test
    covers `"none"` and `None`. `project_overlay match` on the changed paths
    matched no check.
- [x] 2.2 Every parameter comes with its description
  - Test: `libs/imgproc/python/tests/test_le_imgproc.py::TestValueManager::test_descriptions` -- fails today because the binding drops the text
  - Change: `libs/imgproc/python/src/filter_binding.cpp`, `libs/imgproc/python/README.md`, `libs/imgproc/python/tests/test_le_imgproc.py`
  - Validate: `bazel test //libs/imgproc/python:all`
  - Outcome: `ValueManager.descriptions()` returns name to description.
    `bazel test //libs/imgproc/python:all`: 4 of 4 passed. With the binding of
    `HEAD` put back for one run, `test_descriptions` failed. The test asserts
    that `descriptions()` has the keys of `values()`, that every text is a
    non-empty string, and that the one for `grad_kernel_size` names the kernel
    size. `project_overlay match` on the changed paths matched no check.
- [x] 2.3 The documented parameter names of the detectors exist
  - Test: `libs/lsd/python/tests/test_le_lsd.py::TestValueManager::test_documented_names_exist` -- fails today because docstrings name `nfa_log_eps`, `split_min_len`, `edge_pat_tol` and `burns_partitions`
  - Change: `libs/lsd/python/src/lsd_binding.cpp`, `libs/lsd/python/README.md`, `libs/lsd/python/tests/test_le_lsd.py`
  - Validate: `bazel test //libs/lsd/python:all`
  - Outcome: the docstrings of CP, Burns, EL and EP and the README sample now
    use `edge_pattern_tolerance`, `edge_partitions`, `split_min_length`,
    `nfa_log_e`, `edge_min_pixels` and `split_error_distance`; `edge_pat_tol`
    stays for EP, where it exists. `bazel test //libs/lsd/python:all`: 2 of 2
    passed. With the binding of `HEAD` put back for one run, the cases of CP,
    Burns, EL and EP failed. The test asserts that each of the seven docstrings
    names at least one parameter and no name that `values()` lacks.
    `project_overlay match` on the changed paths matched no check.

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
