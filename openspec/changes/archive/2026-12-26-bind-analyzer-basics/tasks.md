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

- [x] 3.1 All lines of a detection arrive as one array
  - Test: `libs/lsd/python/tests/test_le_lsd.py::TestArrays::test_line_segments_array_matches_segments` -- fails today because no such method exists
  - Change: `libs/lsd/python/src/lsd_binding.cpp`, `libs/lsd/python/README.md`, `libs/lsd/python/tests/test_le_lsd.py`
  - Validate: `bazel test //libs/lsd/python:all`
  - Outcome: `LsdBase.line_segments_array()` fills an `(n, 6)` array of the
    detector's number type in one C++ loop, so every detector inherits it.
    `bazel test //libs/lsd/python:all`: 2 of 2 passed. The method is new, so
    the binding of `HEAD` has nothing to call. The test asserts, for the seven
    detectors in both number types, that the array is C-contiguous, equals the
    values read from `line_segments()` one by one, is `(0, 6)` without lines
    and keeps its numbers over the next `detect`. `project_overlay match` on
    the changed paths matched no check.
  - Outcome: measured in a release build (`bazel build --config=release //python:lsfm_wheel`) on a 1200 x 1792 image with 40,509 lines of `LsdEL_f64`: `detect` 32.5 ms, `line_segments_array()` 0.14 ms and equal to the values of `line_segments()`; the magnitude by name 0.04 ms, the direction 30 ms, `segment_map()` 1.2 ms, a `line_profile` with 49 offsets on a line of 298 pixels 0.1 ms; the longest stall of another Python thread during nine detections 0.8 ms.
- [x] 3.2 A function labels each pixel with its edge segment
  - Test: `libs/edge/tests/test_segment_map.cpp::SegmentMap.LabelsEachPixelWithItsSegment` -- fails today because the function does not exist
  - Change: `libs/edge/include/edge/segment_map.hpp`, `libs/edge/tests/test_segment_map.cpp`, `libs/edge/README.md`
  - Validate: `bazel test //libs/edge:test_segment_map`
  - Outcome: `lsfm::segmentMap(segments, indexes, size)` returns the
    `CV_32SC1` label image; a segment ending beyond `indexes` or a pixel
    outside the image throws `std::out_of_range`, so nothing is written out of
    bounds. `bazel test //libs/edge:test_segment_map`: passed. The header is
    new, so the test does not compile without it. It asserts every pixel of a
    5x4 map, with -1 outside the segments and the later segment on a shared
    pixel, a map of -1 and an empty one without segments, and the two throws.
    `project_overlay match` on the changed paths matched no check.
- [x] 3.3 The edge linking and pattern detectors return their maps
  - Test: `libs/lsd/python/tests/test_le_lsd.py::TestArrays::test_segment_and_pattern_maps` -- fails today because the detectors have no such methods
  - Change: `libs/lsd/python/src/lsd_binding.cpp`, `libs/lsd/python/README.md`, `libs/lsd/python/tests/test_le_lsd.py`
  - Validate: `bazel test //libs/lsd/python:all`
  - Outcome: `segment_map()` on `LsdEL` and `LsdEP` and `pattern_map()` on
    `LsdEP` and `LsdCP` call `lsfm::segmentMap` with the size of the stored x
    gradient and release the global lock meanwhile.
    `bazel test //libs/lsd/python:all`: 2 of 2 passed. The methods are new, so
    the binding of `HEAD` has nothing to call. `EdgeSegment` lists of a
    detector are not reachable from Python, so the test draws three separate
    disks, whose outlines are one closed edge each: in both number types each
    map is `int32` of the image's shape, labels only pixels within 1.5 of an
    outline, uses every label from 0 up and no other, and keeps each label on
    one disk; `segment_map` has exactly one label per disk, `pattern_map`
    several. It also asserts an empty array before `detect`, -1 everywhere for
    a black image and that neither name is in EL's or EP's
    `image_data_descriptor()`. `project_overlay match` on the changed paths
    matched no check.
- [x] 3.4 Asking for one layer computes only that layer
  - Test: `libs/lsd/tests/test_lsd_implementations.cpp::LSDTest.NamedLayerLeavesDirectionUncomputed` -- fails today because `imageData(name)` builds every layer; it also compares each layer read by name with the one in the list
  - Change: `libs/lsd/include/lsd/ld_base.hpp`, `libs/lsd/include/lsd/lsd_el.hpp`, `libs/lsd/include/lsd/lsd_ep.hpp`, `libs/lsd/include/lsd/lsd_hcv.hpp`, `libs/lsd/tests/test_lsd_implementations.cpp`
  - Validate: `bazel test //libs/lsd/...`
  - Outcome: `imageData(name)` is virtual; `LsdEL`, `LsdEP`, `LdHough` and
    `LsdHoughP` answer it from their edge source without building the list,
    and `LsdLd` and `LsdLdES` (`lsd_ld.hpp`) forward to the line detector the
    same way. `LsdBurns` (`lsd_burns.hpp`) needed
    `using LsdBase<FT, LPT>::imageData;`, or `-Woverloaded-virtual` fails the
    build. `bazel test //libs/lsd/...`: 12 of 12 passed; `bazel build //...`:
    passed. With the headers of `HEAD` put back for one run, the test failed
    for all six detectors it uses. It asserts that `detect` and reading every
    layer but `dir`, and an unknown name, which gives an empty `Mat`, leave the
    direction uncomputed, and that each layer read by name has the data, size
    and type of its entry in the list. `project_overlay match` on the changed
    paths matched no check.
- [x] 3.5 Another Python thread keeps running while a layer is computed
  - Test: `libs/lsd/python/tests/test_le_lsd.py::TestThreads::test_layer_lets_other_threads_run` -- fails today because `image_data_by_name` keeps the global lock
  - Change: `libs/lsd/python/src/lsd_binding.cpp`, `libs/lsd/python/README.md`, `libs/lsd/python/tests/test_le_lsd.py`
  - Validate: `bazel test //libs/lsd/python:all`
  - Outcome: `image_data_by_name` and the `image_data` bindings of `le_lsd`
    release the global lock during the C++ call. `LsdFGioi` and `LsdEDLZ`
    inherit the released `image_data_by_name`, which reads only stored layers
    there. `bazel test //libs/lsd/python:all`: 2 of 2 passed; `test_le_lsd`
    with `--runs_per_test=20`: passed 20 times. With the releases of these two
    methods taken out for one run, all six new cases failed with 1 tick during
    0.038 s to 0.050 s. The test asserts that a second Python thread ticks at
    least five times while `LsdEL`, `LsdEP` and `LsdHoughP` compute the
    direction, asked for by name and with all layers. `project_overlay match`
    on the changed paths matched no check.

## 4. WP-004 Sample the profile of a line

Depends: none
Touches: `libs/geometry/python/`

- [x] 4.1 The mean and deviation across a line come back per offset
  - Test: `libs/geometry/python/tests/test_le_geometry.py::TestLineProfile::test_ramp_gives_known_mean_and_deviation` -- fails today because no such function exists
  - Change: `libs/geometry/python/src/geometry_binding.cpp`, `libs/geometry/python/README.md`, `libs/geometry/python/tests/test_le_geometry.py`
  - Validate: `bazel test //libs/geometry/python:all`
  - Outcome: `line_profile` and `line_profile_f64` return `(mean, std)`, two
    float64 arrays, from the samples `lsfm::Mean` collects with linear
    interpolation; a positive offset moves along the segment's normal, the
    deviation is divided by the number of samples, and the global lock is
    released while sampling. `bazel test //libs/geometry/python:all`: passed.
    The functions are new, so the binding of `HEAD` has nothing to call. The
    test asserts, for both segment types, that on an image whose pixels hold
    their column a line across the ramp has deviation 0 and a mean that moves
    by the offset against x for a normal of (-1, 0), the reversed line the
    other way, and a line along the ramp keeps mean 25 and the known deviation
    at every offset, also with `step=2`. `project_overlay match` on the changed
    paths matched no check.
- [x] 4.2 The profile reads every layer type a detector returns, and a gap where the line leaves the image
  - Test: `libs/geometry/python/tests/test_le_geometry.py::TestLineProfile::test_layer_types_and_border` -- fails today because no such function exists
  - Change: `libs/geometry/python/src/geometry_binding.cpp`, `libs/geometry/python/tests/test_le_geometry.py`
  - Validate: `bazel test //libs/geometry/python:all`
  - Outcome: the image type selects the sampler, any other type or channel
    count raises `ValueError` naming it, as do offsets that are not
    one-dimensional and a step that is not above 0, not finite or so small that
    it would take more than ten million samples. A segment without a direction
    gives NaN. `bazel test //libs/geometry/python:all`: passed. The test
    asserts, for uint8, int8, uint16, int16, int32, float32 and float64, the
    same means on the same ramp, NaN in both arrays exactly at the offsets that
    leave the image and none on its first and last column, and that a line
    sticking out on both sides counts its part inside; further cases assert the
    errors and the empty result for no offsets. Every layer of the `le_lsd`
    detectors, both edge maps included, was passed to the function once without
    error. `clang_tidy` on `geometry_binding.cpp`: no findings;
    `clang-format`, `ruff format --check` and `ruff check`: clean.
    `project_overlay match` on the changed paths matched no check.
