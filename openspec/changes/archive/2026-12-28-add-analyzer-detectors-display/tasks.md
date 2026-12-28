# Tasks

## 1. WP-001 The bindings have every MIT detector

Depends: none
Covers: Every line of a detection arrives in one array; Parameters are described and set; A color detector reads the color image; A profile sets the parameters of a detector

- [x] 1.1 Move the `LsdEL` variant types into the library, SUSAN apart from them
  - Test: `libs/lsd/tests/test_lsd_el_variants.cpp`, `libs/lsd/tests/test_lsd_el_susan.cpp` -- fail today because the headers do not exist
  - Change: `libs/lsd/include/lsd/lsd_el_variants.hpp`, `libs/lsd/include/lsd/lsd_el_susan.hpp`, `libs/lsd/tests/test_lsd_el_variants.cpp`, `libs/lsd/tests/test_lsd_el_susan.cpp`, `libs/lsd/BUILD.bazel`, `apps/line_analyzer/src/el_variants.hpp`, `apps/line_analyzer/src/main.cpp`, `apps/line_analyzer/BUILD.bazel`, `evaluation/python/src/module_el_variants.cpp`, `evaluation/python/BUILD.bazel`, `evaluation/python/tools/optimize_presets.py`, `evaluation/python/README.md`, `libs/lsd/README.md`
  - Validate: `bazel test //libs/lsd/... //evaluation/python:test_el_variants //evaluation/python:test_optimize_presets`, `bazel build //apps/line_analyzer:app_line_analyzer`, `python3 -m tools.ci.targets run doc-check-cpp`, `python3 -m tools.ci.targets run license-check`
  - Outcome: the SUSAN type is `ElSusanVariants<...>::Susan`, which derives from `ElVariants`, so the application and the evaluation module keep their type names; `optimize_presets.py` needed no change. The member group comments were rewritten for `doc-check-cpp`, which now reads them, and the unused `cc_library` load left the application's build file.
- [x] 1.2 Offer `LsdED`, `LsdES` and `LsdHough` in Python
  - Test: `libs/lsd/python/tests/test_le_lsd.py` -- new tests fail today because the three classes do not exist
  - Change: `libs/lsd/python/src/lsd_binding.cpp`, `libs/lsd/python/src/lsd_binding.hpp`, `libs/lsd/python/src/module_le_lsd.cpp`, `libs/lsd/python/tests/test_le_lsd.py`, `libs/lsd/python/README.md`
  - Validate: `bazel test //libs/lsd/python:all`
  - Outcome: the three take no constructor arguments. `bind_checked_detector` and `def_segment_map` in `lsd_binding.hpp` serve the variants of task 1.3 too; `detect` reads a copy of the array, so no layer can refer to freed memory.
- [x] 1.3 Offer the fourteen MIT `LsdEL` variants in Python, with the lines of the variants the presets were tuned on
  - Test: `libs/lsd/python/tests/test_le_lsd.py`, `evaluation/python/tests/test_el_variants.py` -- new tests fail today because `le_lsd` has no variant; the second compares the segments with `el_variants`
  - Change: `libs/lsd/python/src/lsd_variants_binding.cpp`, `libs/lsd/python/src/lsd_binding.hpp`, `libs/lsd/python/src/module_le_lsd.cpp`, `libs/lsd/python/BUILD.bazel`, `libs/lsd/python/tests/test_le_lsd.py`, `evaluation/python/tests/test_el_variants.py`, `evaluation/python/BUILD.bazel`, `libs/lsd/python/README.md`
  - Validate: `bazel test //libs/lsd/python:all //evaluation/python:test_el_variants`, `python3 -m tools.ci.targets run license-check`
  - Outcome: the fourteen classes are in `lsd_variants_binding.cpp`; `test_el_variants` finds their lines equal to those of `el_variants`, `Rcmg` on a color image. A review found `segment_map` not empty before the first `detect` on twelve variants; it now is on all, which `test_no_segment_map_before_the_first_detect` pins.
- [x] 1.4 Refuse the parameter values on which a new detector does not return
  - Test: `libs/lsd/python/tests/test_le_lsd.py` -- a sweep of extreme values over every parameter of the new detectors, each in a child process with a time limit, fails today because 100000 phase congruency scales do not return
  - Change: `libs/imgproc/include/imgproc/pc_lgf.hpp`, `libs/imgproc/include/imgproc/pc_sqf.hpp`, `libs/lsd/python/tests/test_le_lsd.py`, `libs/imgproc/README.md`
  - Validate: `bazel test //libs/imgproc:all //libs/lsd/python:all`, `python3 -m tools.ci.targets run doc-check-cpp`
  - Outcome: the sweep found one parameter that does not return, `grad_numScales` of `LsdELPcsq`; `LsdELPclg` failed only for want of memory under the child's limit. `PCLgf` and `PCSqf` now refuse a number of scales outside 1 to 16, in their setters and constructors, which `test_number_of_scales_is_bounded` pins. No other parameter failed alone. A review then found `grad_mask_size` unbounded: `RCMGradient` now refuses a mask above 15, and on color images a mask and rejection that compare too many pairs (`test_rcmg.cpp`, `test_mask_size_is_bounded`, `test_color_rejection_is_bounded_for_large_masks`). `//libs/imgproc:all`, `//libs/lsd/...` and `//python/lsfm_analyzer:all` pass, 43 tests, as do `format-check-cpp`, `lint-cpp`, `doc-check-cpp` and `typecheck-py`.
- [x] 1.5 Carry parameters over to a variant from Python
  - Test: `libs/algorithm/python/tests/test_le_algorithm.py` -- new tests fail today because `PresetStore` has no `carry_over`
  - Change: `libs/algorithm/python/src/algorithm_binding.cpp`, `libs/algorithm/python/tests/test_le_algorithm.py`, `libs/algorithm/python/README.md`
  - Validate: `bazel test //libs/algorithm/python:all`
  - Outcome: `carry_over` takes any sequence of the dicts, returns a new list, and raises `KeyError` or `TypeError` for a dict it cannot read.

## 2. WP-002 The session and the server offer them

Depends: WP-001
Covers: A session needs no web framework; An image is loaded and prepared; Every line of a detection arrives in one array; Parameters are described and set; Detectors are added to a session; A color detector reads the color image; A profile sets the parameters of a detector; The web server offers installed detectors

- [x] 2.1 Offer the built-in detectors and take added ones
  - Test: `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/tests/test_protocol.py` -- new tests fail today because the session has 7 detectors and no `add_detector`
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/protocol.py`, `python/lsfm_analyzer/__init__.py`, `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/tests/test_protocol.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: `add_detector` calls the factory at once and refuses one that fails or gives no `le_lsd.LsdBase_f64`; a factory gives a new detector on every call. `test_tools.py` and `BUILD.bazel` changed beside the listed files: tests over all detectors leave out `LsdEL RCMG` until it reads color, and allow for the faint lines some filters find. All 6 targets pass.
- [x] 2.2 Add the detectors of installed packages in the web server
  - Test: `python/lsfm_analyzer/tests/test_server.py` -- new tests fail today because the server reads tool entry points only
  - Change: `python/lsfm_analyzer/server.py`, `python/lsfm_analyzer/tests/test_server.py`, `python/lsfm_analyzer/README.md`, `docs/adr/0103-analyzer-detectors.md`, `docs/adr/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:test_server`, `python3 -m tools.ci.targets run adr-check`
  - Outcome: declared detectors are added after the built-in ones in the order of their names, so the list does not depend on the order packages are found in; one under a built-in name is logged and left out like a broken one.
- [x] 2.3 Detect on color with `LsdEL RCMG`
  - Test: `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/tests/test_protocol.py` -- new tests fail today because the session drops the colors
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/protocol.py`, `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/tests/test_protocol.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: a file of any Pillow mode but `1`, `L`, `LA` and `La` has colors, a palette image with a gray palette too, and an array of three channels has them whatever their values; the alpha channel is dropped. The tests over all detectors of `test_tools.py` run `LsdEL RCMG` on a color image again. All 6 targets pass.
- [x] 2.4 Suggest and apply a detector profile
  - Test: `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/tests/test_protocol.py` -- new tests fail today because neither exists; one applies the corner values to every detector with a profile
  - Change: `python/lsfm_analyzer/session.py`, `python/lsfm_analyzer/protocol.py`, `python/lsfm_analyzer/__init__.py`, `python/lsfm_analyzer/tests/test_session.py`, `python/lsfm_analyzer/tests/test_protocol.py`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel test //python/lsfm_analyzer:all`
  - Outcome: all 16 corners of the sliders with both factor extremes are taken by every detector with a profile. A variant is carried over and keeps its kernel where the name starts with `LsdEL` and a space, an added one too. `widget.py` and `test_widget.py` changed beside the listed files: without `apply_profile` among the changing operations, a second view would keep stale parameters. All 6 targets pass.
- [x] 2.5 Time every built-in detector and the image analysis
  - Test: none -- the benchmark reports times and judges none
  - Change: `python/lsfm_analyzer/benchmark.py`, `python/lsfm_analyzer/BUILD.bazel`, `python/lsfm_analyzer/README.md`
  - Validate: `bazel run --config=release //python/lsfm_analyzer:benchmark`
  - Outcome: at 2 megapixels on four cores a request adds at most 14 percent to the bare detection of every one of the 24 detectors, so all meet the target of a fifth. Bare detections take from 50 ms (`LsdES`) to 1.44 s (`LsdEL PCSQ`), a `suggest_profile` request 123 ms. `BUILD.bazel` needed no change.

## 3. WP-003 The page shows them

Depends: WP-002
Covers: Every detector of the session can be chosen; A detector is tuned with profile sliders; How lines are drawn is chosen; A grid can be drawn over the image

- [x] 3.1 Choose every detector on the page, with presets only where there are some
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- new tests fail today because the preset control stays enabled for a detector without presets
  - Change: `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/tests/test_browser.py`, `python/lsfm_analyzer/README.md`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
  - Outcome: the list already held the session's detectors; the presets now follow the answer of `set_detector` and the control is disabled where there are none. `LsdEL RCMG` on a gray image shows the session's own message. The parameter controls are built anew where only the descriptions differ, so no tooltip stays from another detector.
- [x] 3.2 Tune a detector with the profile sliders
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- new tests fail today because the page has no profile controls
  - Change: `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/tests/test_browser.py`, `python/lsfm_analyzer/README.md`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
  - Outcome: the section `Profile` lies in the detector's group under `preset`. `suggest_profile` is asked once per prepared image while the section is open, and `Auto from image` takes the answer held, so the button waits for it; a failed one is asked again for another image, or when the section is opened anew. `Reset` puts the sliders back and changes no parameter, as the application's does.
- [x] 3.3 Choose the line color, hide lines and show normals and end marks
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- new tests fail today because the page has none of these controls
  - Change: `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/tests/test_browser.py`, `python/lsfm_analyzer/README.md`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
  - Outcome: the choices are in a section `Display` under `shown`, closed at first. The lines' buffer holds each normal, so normals and marks are instanced draw calls and a new length or color rebuilds nothing. A previewed move draws the normal the session answers, a dragged line the perpendicular on the side the old one was. The selected line keeps its magenta. Hidden lines, the selected one included, are not drawn; the lines of `Show before` stay, in cyan.
- [x] 3.4 Draw a grid over the image on request
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- new tests fail today because the page has no grid
  - Change: `python/lsfm_analyzer/web/viewer.ts`, `python/lsfm_analyzer/static/viewer.js`, `python/lsfm_analyzer/tests/test_browser.py`, `python/lsfm_analyzer/README.md`
  - Validate: `python3 -m tools.ci.targets run web-check`, `python3 -m tools.ci.targets run test-browser`
  - Outcome: the switch is in the section `Display`. The grid's coordinates are those of the line table, whole pixels at their middles, and only the lines in view are built, at most a few dozen. It is blended, so the image shows through. The 140 browser tests pass.

## 4. WP-004 lsfm-contrib brings its detectors

Depends: WP-003
Covers: The contrib wheel declares its detectors

- [x] 4.1 Offer the SUSAN detector in a contrib module of its own
  - Test: `libs/lsd/python/tests/test_le_lsd_susan.py` -- fails today because there is no `le_lsd_susan`
  - Change: `libs/lsd/python/src/module_le_lsd_susan.cpp`, `libs/lsd/python/tests/test_le_lsd_susan.py`, `libs/lsd/python/BUILD.bazel`, `python/BUILD.bazel`, `python/CONTRIB_NOTICES.txt`, `tools/license_check.py`, `docs/LICENSES.md`, `docs/BAZEL.md`, `libs/lsd/python/README.md`
  - Validate: `bazel test //libs/lsd/python:all`, `bazel build //python:lsfm_contrib_wheel`, `python3 -m tools.ci.targets run license-check`, `python3 -m tools.ci.targets run core-build`
  - Outcome: `detect` refuses anything but a non empty `uint8` gray array and reads a copy; a sweep of extreme parameter values and tiny images in a child process found no crash or hang. `license_check.py` forbids `lib_lsd_susan` to core targets, and `cquery` finds no path from `le_lsd_susan` to the AGPL code. `.ruff.toml` changed beside the listed files, to list the module as first-party.
- [x] 4.2 Declare the three contrib detectors in the `lsfm-contrib` wheel
  - Test: `python/tests/test_contrib_wheel.py` -- fails today because the wheel has no entry points
  - Change: `python/tests/test_contrib_wheel.py`, `python/BUILD.bazel`, `docs/BAZEL.md`, `python/lsfm_analyzer/README.md`, `docs/internal/backlog.md`
  - Validate: `bazel test //python:all`, `python3 -m tools.ci.targets run license-check`
  - Outcome: the test unpacks the wheel, and a session runs each declared detector with every preset and the default profile. That failed for `LsdEDLZ`, whose switch `validate` is a whole number while presets and profiles give `true` or `false`; `session.py` and `test_session.py` changed beside the listed files, so that only presets and profiles turn such a switch into 0 or 1.
- [x] 4.3 Name the SUSAN detector's wrapper and module where the third-party code is described
  - Test: none -- prose; the file lies under `third-party/`, where the project stops a run for a person
  - Change: `third-party/contrib/README.md`
  - Validate: `python3 -m tools.ci.targets run license-check`
  - Outcome: the edit under `third-party/` was approved by the author of the request on a decision card, "Yes, edit that file": its table of targets that use third-party code also names the new SUSAN module. The approval covers that table alone, which gained the rows of `lib_lsd_susan` and `le_lsd_susan`; nothing else under `third-party/` changed, so the sentence below the table on what `lsfm_contrib_wheel` packages still names two modules.
