# Backlog

Open work that has no branch yet. An item becomes a change on the branch that
executes it and is ticked off (removed) in that same change.

## Continuous integration

CI runs `make check` on every ready pull request (see
[CI](../development/ci.md)), with the license check, the core-only build and
the `py_test` exit-status check among its steps. These checks are still to
come; each one would have caught a bug that was fixed by hand instead.

- **`-ffast-math` removal.** Release builds no longer use `-ffast-math`. Run the
  Google Benchmark targets (`//libs/lsd:bench_lsd` and others) before and after
  to record the cost, on a fixed machine.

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

### Text

- **The 3D part of `libs/geometry/python/README.md`** uses names the binding does not
  have: the constructor and properties of `LineSegment3`, and methods of `Line3` and
  `Plane`.
- **The precise sub-pixel flags of `LsdEL`, `LsdEP` and `LsdLd`** (`*_USE_PRECISE_SPE`)
  change nothing with their default estimator, `PixelEstimator`, though the header
  comments and `libs/lsd/python/README.md` say they refine the points.

- **`python/lsfm` says or does other than it should.** `ratio_threshold` of
  `reconstruct_lines_stereo` is validated and not used; its line merge returns
  single-precision segments among double-precision ones, which
  `project_line_segments` rejects; `TestImages` looks for BSDS500 in runfiles under
  a name Bazel does not give it, and in manifest-only mode knows no `_main/` path.
  The docstrings of `evaluate_reconstruction` and `show_images` and the differing
  defaults of `render_textured` and `render_all_textured_views` mislead.

### Concept pages

Each page brings its report, or the reason why there is none yet.

- **Joining lines and testing them against chance:** `LineMerge`, `LineConnect`,
  `LineContinuityOptimizer` and the NFA filter.
- **3D line reconstruction from several views** (`MultiviewStereo`). Two pictures
  have [their page](../concepts/stereo-lines.md).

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

### New measurements

- **`PrecisionOptimize` on detected lines.** Its optimizers are compared on random
  starts alone. Measure the error of the end points before and after on scenes that
  `lsfm.synthetic` renders, where the true lines are known.
- **Joining lines and the NFA filter.** Only run times are known. Measure what each
  does to precision, recall and the number of lines.
- **The left-right and the generic descriptors** have tests, but no scores on photos.
- **The photo tables of the [line graph report](../results/line-graph.md).** They were
  made with an earlier version, as the report says.
- **Run times against the thesis.** Its tables are older than C++20, the removal of
  `-ffast-math` and the fixes to the detectors. Repeat them on the machine it used.
- **The tables of the thesis.** The programs in `evaluation/thesis` are here, but not
  their results. Store the tables with the settings and images they were made with,
  and note where they differ from the thesis.

## Line Analyzer as a web app

The package [`lsfm_analyzer`](../../python/lsfm_analyzer/README.md) shows the
Line Analyzer in Jupyter, in other web pages and on its own page: one front end,
one Python core on the `lsfm` bindings, and an adapter per host. It holds no GPL
code, unlike `apps/line_analyzer`, and it detects, tunes, inspects, changes and
evaluates lines, and runs tools. Each step below adds something the application
does beyond that or closes a gap, and is one change and one pull request.

It has to be at least as fast as the Qt application from the click to the drawn
result. Both run the same detectors, so every step keeps the conversions around
them small: arrays and buffers instead of one object per line, no copy into
another number format, and no work for a layer or a table row nobody looks at.

- **Phase arrows and quadrature layers.** The application draws arrows at the
  phase, and at phase and direction, and shows the responses of the quadrature
  detectors, such as energy and phase. The bindings give none of them, so the
  page draws gradient arrows and the layers of `le_lsd` alone.
- **The example generator and the images disagree.**
  `tools/scripts/generate_example_gt.py` writes `example_lines.png`,
  `example_challenge.png` and their ground truth under `resources/datasets`,
  while the repository holds `synthetic_simple.png` and
  `synthetic_challenge.png`, and the Qt application's example buttons read the
  generated files, not the committed images and their ground truth.

## Other

- **Wrong matches in `reconstruct_lines_stereo`.** `StereoConfig.ratio_threshold` is
  not used, and the stereo filter allows any positive disparity, so wrong matches are
  triangulated. About a quarter of the kept lines are more than 5 % off in depth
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
  fixing if the web version replaces it.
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
- **Doc comments the check does not accept yet.** About 1,700 findings in
  `tools/cpp/doc-comments-baseline.txt`, mostly comments without `@brief`
  and parameters without `@param`. Fix a header's, then rewrite the list.
- **The bindings cannot be built with `--config=release`.**
  `BAZEL_FLAGS=--config=release` fails for `bindings-env`, since
  `tools/bazel/python/bridge.py` passes the flags to `bazel query` too, which does
  not know the config. The reports pass `--compilation_mode=opt` instead.
