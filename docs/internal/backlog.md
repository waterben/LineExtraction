# Backlog

Open work that has no branch yet. An item becomes a change on the branch that
executes it and is ticked off (removed) in that same change.

## Continuous integration

CI is waiting for the move of this repository to the starter template, which
brings its own CI. These checks were postponed until then; each one would have
caught a bug that was fixed by hand instead.

- **Build and test from a fresh clone.** Run `bazel test //libs/... //python/...`
  and `bazel build //evaluation/... //examples/... //python:lsfm_wheel` on a
  clean checkout. A fresh clone once failed because files of the local OpenCV
  registry overlay were never committed and its patch had been rewritten by
  the trailing-whitespace hook.
- **Python tests must be able to fail.** Every `py_test` now ends in
  `sys.exit(pytest.main(...))`; before that, pytest's exit status was dropped
  and failing Python tests passed. Add a check that every `py_test` main file
  propagates the status (for example a grep in CI, or a shared runner macro in
  `tools/bazel/` that all `py_test` targets use).
- **License check.** Run `python3 tools/license_check.py`. It fails when a core
  target (`//libs/...` without the `contrib` tag, or the wheel) reaches code
  under `third-party/contrib/`, `third-party/qplot*` or
  `@opencv_contrib//:xfeatures2d`. See `docs/LICENSES.md`.
- **Core-only build.** `bazel build //... --build_tag_filters=-contrib` and
  `bazel test //... --test_tag_filters=-contrib` keep the MIT part building on
  its own.
- **Sanitizers.** An ASan/UBSan job over the C++ and Python tests. A dangling
  reference in `Plane::origin()` crashed the Python tests and went unnoticed in
  C++.
- **Format and lint.** clang-format, buildifier and ruff in check mode, as the
  pre-commit hooks run them.
- **CMake build.** The CMake build is maintained beside Bazel but was not
  built when the contrib targets were split (`lib_lsd_contrib`,
  `lib_imgproc_contrib`); build it once in CI.
- **Qt build.** Build `//apps/line_analyzer` where Qt5 is available.
- **`-ffast-math` removal.** Release builds no longer use `-ffast-math`. Run the
  Google Benchmark targets (`//libs/lsd:bench_lsd` and others) before and after
  to record the cost, on a fixed machine.

## Other

- **LBD and pairwise matcher provenance.** Confirm whether
  `libs/lfd/include/lfd/FeatureDescriptorLBD.hpp` and `PairwiseLineMatcher.hpp`
  were rewritten or copied from Lilian Zhang's LineMatchingLib, and record the
  answer in `docs/LICENSES.md`.
- **qplot3d origin.** Compare `third-party/qplot3d/` with upstream QwtPlot3D
  0.2.x to confirm the version and where the Qt5 changes came from.
- **Optional contrib wheel.** `le_lsd_contrib` and `le_imgproc_contrib` are not
  in the MIT wheel. If Python users outside Bazel need them, add a separate
  wheel with AGPL-3.0 metadata rather than adding them to `lsfm`.
