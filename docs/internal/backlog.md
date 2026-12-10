# Backlog

Open work that has no branch yet. An item becomes a change on the branch that
executes it and is ticked off (removed) in that same change.

## Continuous integration

CI runs `make check` on every ready pull request (see
[CI](../development/ci.md)), with the license check, the core-only build and
the `py_test` exit-status check among its steps. These checks are still to
come; each one would have caught a bug that was fixed by hand instead.

- **Sanitizers.** An ASan/UBSan job over the C++ and Python tests. A dangling
  reference in `Plane::origin()` crashed the Python tests and went unnoticed in
  C++.
- **CMake build.** The CMake build is maintained beside Bazel but was not
  built when the contrib targets were split (`lib_lsd_contrib`,
  `lib_imgproc_contrib`); build it once in CI.
- **Qt build.** Build `//apps/line_analyzer` where Qt5 is available.
- **`-ffast-math` removal.** Release builds no longer use `-ffast-math`. Run the
  Google Benchmark targets (`//libs/lsd:bench_lsd` and others) before and after
  to record the cost, on a fixed machine.

## Other

- **Header warnings.** `.bazelrc` requests the `system_include_paths` feature,
  so a target's `includes` reach its dependents as system paths and their
  headers' warnings stay hidden. Without it, `-Werror` rejects
  `libs/lfd/include/lfd/MotionLineFilter.hpp`, `MotionLineMatcher.hpp` and
  `PairwiseLineMatcher.hpp` (sign comparisons, unused parameters and
  variables) and the hidden `OptionManager::setOptionImpl` overloads. Fix the
  headers, then drop the feature.
- **`setOptionImpl(FT)` does not override for `float`.** `GlobalRotationFilter`,
  `StereoLineMatcher` and the other `OptionManager` subclasses declare
  `setOptionImpl(const std::string&, FT)`, while the base's virtual takes
  `double`. For `FT = float` the subclass method is an overload, not an
  override, so an option set through the base may never reach it. A
  using-declaration keeps both visible; decide whether the subclasses should
  take `double`.

- **LBD and pairwise matcher provenance.** Confirm whether
  `libs/lfd/include/lfd/FeatureDescriptorLBD.hpp` and `PairwiseLineMatcher.hpp`
  were rewritten or copied from Lilian Zhang's LineMatchingLib, and record the
  answer in `docs/LICENSES.md`.
- **qplot3d origin.** Compare `third-party/qplot3d/` with upstream QwtPlot3D
  0.2.x to confirm the version and where the Qt5 changes came from.
- **Optional contrib wheel.** `le_lsd_contrib` and `le_imgproc_contrib` are not
  in the MIT wheel. If Python users outside Bazel need them, add a separate
  wheel with AGPL-3.0 metadata rather than adding them to `lsfm`.
