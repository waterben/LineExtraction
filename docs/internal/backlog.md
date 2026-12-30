# Backlog

Open work that has no branch yet. An item becomes a change on the branch that
executes it and is ticked off (removed) in that same change.

## Detectors

- **Edge drawing forgets a second strong neighbor.** When `EsdDrawing` and
  the edge linking and pattern detectors turn to one side of an edge, they mean to keep the pixel on the
  other side as a new start if it is stronger than the one straight ahead
  (`vp > v` in `edge/edge_drawing.hpp`, `edge/edge_linking.hpp` and
  `edge/edge_pattern.hpp`). The comparison comes after the value it needs is
  overwritten, so it is never true for one of the two sides. A fix changes the
  lines of `LsdEL` and `LsdEP`: measure them against the ground truth and
  search their presets again.

## Documentation and results

What the library does beyond the thesis is to stand in this repository, with what
was measured. [The start page](../README.md) says where a concept page and a report go,
and [Since the thesis](../since-the-thesis.md) lists what is new. These are the gaps
that are left, in the order to close them; each item is one change.

A report says what was compared, on which data and with which command, and shows the
values before and after. Figures come from data anyone can get.

### Commands for every figure

A figure comes with the command in the repository that prints it, its "before" value
included. These are the places where one is missing.

- **The "before" of a change.** A report that compares with an older commit does not
  build that commit: it was checked out and run by hand. A script that builds a given
  commit in a worktree of its own and runs a benchmark on it, and the commit named in
  each such report, would let the "before" values be repeated.
- **What only a pull request states.** [Since the thesis](../since-the-thesis.md)
  links pull requests for some changes. Where such a change claims a result, measure
  it with a program in the repository on data anyone can get, and report it.
- **[Line graph report](../results/line-graph.md).** The other choices on ETH3D were
  scored with a script that is not in the repository, the table of the matching time
  names no program, and nothing writes the point files that `--points` reads.
- **[Detector scores](../results/detector-scores.md).** No command gives the Wireframe
  columns and tables, the variants of `LsdEL` with the preset of `LsdEL`, the former
  presets or the image properties.
- **The `lsfm_analyzer` README.** Panning with 100,000 segments, the times of the Qt
  application, and the times of `th_dir` and of the line graph on
  `resources/windmill.jpg` have no program.
- **The junction test of `libs/lsd`.** The README states figures of three more sets of
  rendered scenes, which no program prints.
- **The BSDS500 folder.** The reports on line matching and on the color morphological
  gradient leave its path to the reader, though Bazel fetches the photos.

### Defects found while measuring

- **Color edges add less than in the thesis.** The information gain of color over
  gray edges is 0.3 to 2.1 points lower. Neither gradient as it was in the thesis release
  gives the thesis' values, so it takes the build or the images the thesis used to tell
  why ([measured](../results/thesis-tables.md)).
## Line Analyzer migration

After the web Line Analyzer release, adapt both apps during the transition so the
web app can become the sole actively developed Line Analyzer.

1. **Share settings, examples, and help.** Keep the existing detector preset source.
   Give built-in tool, preprocessing, and display settings stable IDs and reuse their
   types, units, defaults, ranges, choices, and availability rules across Qt and web.
   Keep host-specific differences explicit. Share portable Markdown topics and
   illustrations, generate setting tables from the definitions, and keep app-specific
   instructions where workflows differ. Verify local images in Qt, the wheel, and an
   offline notebook. Keep shared resources independent of optional contrib and Qt
   plotting dependencies.
2. **Track effective differences and close the agreed gaps.** Generate a CI comparison
   of the controls Qt and web actually offer, including optional-feature conditions.
   Require a reason and disposition for each intentional difference, and fail on new
   differences or stale exceptions. Use the report to review defaults and identify
   migration gaps. Cover detection, tuning, optimization, and ground-truth inspection,
   and decide which dataset-picker, colormap, and tool options still need a web
   equivalent. Check actual behavior on synthetic fixtures before aligning defaults
   or retiring a control.
3. **Deprecate Qt after the migration is verified.** Document the web replacement or
   approved retirement for each required Qt workflow. Verify the agreed workflows
   before announcing deprecation in the release and project documentation. Direct
   new feature development to the web app. Decide on removing the legacy source and
   build target separately.

See the [Qt analyzer](../../apps/line_analyzer/README.md),
[web analyzer](../../python/lsfm_analyzer/README.md), and
[detector presets](../concepts/detector-presets.md).

## Other

- **Wrong matches in `reconstruct_lines_stereo`.** The stereo filter allows any
  positive disparity, so wrong matches are triangulated. About a fifth of the kept
  lines are more than 5 % off in depth
  ([report](../results/reconstruction-benchmark.md)).
- **The rotation filter rejects fewer wrong pairs** than before it was written new,
  for example 36 % instead of 55 % at 45°
  ([report](../results/line-matching.md#rotation-filter)).
- **The `wheel` target builds no wheel.** `python3 -m tools.ci.targets run wheel`
  (`.agents/project.toml`) looks for `py_wheel` rules under the C++ roots alone,
  `libs`, while every wheel is in `//python`, so it finds none. A release is not
  affected: `tools/release/build.sh` searches `//python` too.
- **The Line Analyzer spends seconds on dense results.** At 40,000 lines the
  detection takes 50 ms and a run about 8 s: removing the old lines from the
  plot takes over 4 s, and filling the table and the plot over 2 s. Not worth
  fixing: the application stays as a legacy app, beside the web version.
- **The two York Urban scripts write different photos into one folder.** The
  photos of `setup_york_urban.sh` differ from those of
  `setup_york_urban_lines.sh`, so the [detector scores](../results/detector-scores.md) come out only with
  the latter's.
- **LBD gives non-finite descriptor values** for a segment shorter than one pixel,
  and by the same code for any segment whose support region has no gradient:
  the last normalization in `lfd/FeatureDescriptorLBD.hpp` divides by the norm
  without a guard, unlike the two before it.
- **`docs/development/notebooks.md` says other than the notebooks do.** It says that
  Ruff formats the code cells and that a notebook never edits `sys.path`. `.ruff.toml`
  leaves notebooks out of formatting, and nearly every notebook adds the Bazel output
  folders to `sys.path`. Decide which should hold.
- **Suspected defects found while documenting the headers.** Found by reading the
  code; confirm each with a test before fixing it.
  - Wrong results: `geometry/line.hpp` `world2line(point)` has no `return`;
    `geometry/cameracv.hpp` never sets `transCV_` in the constructor from camera, translation
    and Rodrigues rotation; `geometry/camera.hpp` scalar and vector `focal2Fov` use different
    formulas; `imgproc/image_operator.hpp` `FastNlMeansOperator` tests `depth() == 3` where it
    means `channels() == 3`; a copied `utility/value_manager.hpp` `ValueManager` still sets the
    parameters of the original.
  - Memory and ranges: `edge/nms.hpp` `EMap8::NUM_DIR` is 4 for 8 directions, so
    `edge/edge_pattern.hpp` and `edge/edge_linking.hpp` can read past a table;
    `edge/edge_simple.hpp` `detect` has no border check; `edge/split.hpp` `ExtSplitCheck` uses
    `cols` as the row stride and narrows `mag_max_`; `lfd/FeatureDescriptor.hpp` `createMat`
    reuses a matrix of another type; `edge/spe.hpp` truncates the offset of integer magnitudes.
  - Does not compile when used: `geometry` `decomposeHom` (2D), `Pose::transform`,
    3D `matxMulDir`, `CameraHom::projectH`, `intersection(const Line&)`, the normal distance
    helpers of `line3.hpp` and the `polygon.hpp` vertex accessors; `edge` `index.hpp`
    (`toVec`), `FitLine::apply` with index iterators, and `process<...>` of
    `NonMaximaSuppression` and `ZeroCrossing`.
- **The doc comment check skips declarations.** `tools/cpp/doc_comments.py` reads
  only the spelling location clang gives, so after a macro from another file (such as
  `CV_8S`) it can take the declarations that follow for another header's. A copy that
  also follows the expansion location reports about 1,000 findings in the library's
  headers that the check passes. Fix the check, then document what it reports.
- **The bindings cannot be built with `--config=release`.**
  `BAZEL_FLAGS=--config=release` fails for `bindings-env`, since
  `tools/bazel/python/bridge.py` passes the flags to `bazel query` too, which does
  not know the config. The reports pass `--compilation_mode=opt` instead.
