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

- **Speed and quality ratings in `libs/lsd/README.md`.** The stars of its overview
  table and the comparison under "Performance" are not measured, and contradict the
  [detector scores](../results/detector-scores.md): `LsdFBW` has more stars for speed
  than `LsdEL`, which is about three times as fast. Replace them with a link to the
  scores.
- **Where `LsdFGioi` comes from.** `libs/lsd/README.md` and `lsd/lsd_fgioi.hpp` read
  it as "Fusion of Global and Local Information" and call it PLSD. It is the LSD of
  Grompone von Gioi, Jakubowicz, Morel and Randall, named after its first author.
- **Three smaller errors.** The configuration example of `libs/lfd/README.md` calls
  `valueMinDistance`, `valueMaxRatio` and `valueEpipolarThreshold`, which do not
  exist. `libs/edge/README.md` names the BSD license, while the library is MIT. The
  main README speaks of "both build systems", and Bazel is the only one.
- **Classes without any description.** `LineUncertainty` and `geometry/multiview.hpp`
  are in no document, and `fit_line_segments` is in a notebook alone. `LsdEDTA` and
  `LsdLdES` are named in [Line detectors](../concepts/line-detectors.md), but no README
  says how to use them.
- **Detectors with a table row alone.** `libs/lsd/README.md` has a section for
  `LsdEDLZ`, `LsdFGioi` and `LsdBurns`. `LsdCC`, `LsdCP`, `LsdFBW`, `LsdEL` and
  `LsdEP` need one too, with their parameters and an example.
- **A README for the Python package `lsfm`,** with its reconstruction, its synthetic
  scenes, its test data and its notebook helpers.
- **Notebooks for what is new:** matching by the line graph, the coverage score, the
  test of lines against chance, and the color gradient.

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

- **Edge detection and zero crossings.**
- **Line matching:** the pairwise matcher with the rotation filter, and the stereo and
  motion matchers.
- **Line refinement:** `PrecisionOptimize` and its optimizers.
- **Joining lines and testing them against chance:** `LineMerge`, `LineConnect`,
  `LineContinuityOptimizer` and the NFA filter.
- **Color gradients:** the color morphological gradient and `ColorSobelDerivative`.
- **3D line reconstruction.**

### Results that stand in pull requests alone

- **Line matching.** The pairwise matcher and the rotation filter, old against new
  ([117](https://github.com/waterben/LineExtraction/pull/117),
  [127](https://github.com/waterben/LineExtraction/pull/127)), and the fixes of the
  stereo and motion matchers
  ([104](https://github.com/waterben/LineExtraction/pull/104)). No program in the
  repository repeats these figures, so add one first.
- **The line optimizer without dlib.** Time per line and error of the end points for
  each optimizer, over 2,000 random starts
  ([52](https://github.com/waterben/LineExtraction/pull/52),
  [53](https://github.com/waterben/LineExtraction/pull/53)).
- **The color morphological gradient,** old against new: times, and the share of equal
  magnitudes ([124](https://github.com/waterben/LineExtraction/pull/124)).
- **The former presets beside the current ones,** in the detector scores
  ([120](https://github.com/waterben/LineExtraction/pull/120),
  [128](https://github.com/waterben/LineExtraction/pull/128),
  [130](https://github.com/waterben/LineExtraction/pull/130)).
- **Zero crossings and large Sobel kernels.** Edge pixels before and after the fixes
  ([105](https://github.com/waterben/LineExtraction/pull/105)).

### New measurements

- **The gain of the color gradient.** `ColorSobelDerivative` has tests but no scores.
  Compare it with the gray gradient on York Urban and Wireframe.
- **`PrecisionOptimize` on detected lines.** Its optimizers are compared on random
  starts alone. Measure the error of the end points before and after on scenes that
  `lsfm.synthetic` renders, where the true lines are known.
- **Joining lines and the NFA filter.** Only run times are known. Measure what each
  does to precision, recall and the number of lines.
- **The 3D reconstruction.** Its one stored table,
  `evaluation/evaluation/python/reports/recon_benchmark.csv`, lies in a misplaced
  folder and covers one scene, with a median reprojection error of 125 px. It is older
  than the fix that drops the pairs the rotation filter rejects
  ([121](https://github.com/waterben/LineExtraction/pull/121)). Remove it, run the
  benchmark again on several scenes, and look for another cause only if the errors
  stay.
- **The LBD report again.** [It](../results/line-descriptors.md) is of March 2026,
  before the fixes to the descriptor and to the sampling. Look at its finding that 11
  bands match better than the default of 9.
- **The left-right and the generic descriptors** have tests, but no scores on photos.
- **The photo tables of the [line graph report](../results/line-graph.md).** They were
  made with an earlier version, as the report says.
- **Run times against the thesis.** Its tables are older than C++20, the removal of
  `-ffast-math` and the fixes to the detectors. Repeat them on the machine it used.
- **The tables of the thesis.** The programs in `evaluation/thesis` are here, but not
  their results. Store the tables with the settings and images they were made with,
  and note where they differ from the thesis.

### GPU results

- **A link to them.** The measurements and specs of the GPU code are on the `cuda`
  branch alone. Until it is merged, link its `evaluation/performance/README.md` from
  the main README.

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

- **Slow direction layers.** At 2 megapixels the `dir` layer of `LsdEL` and
  `LsdEP` takes about 40 ms to compute and 20 ms to show, about as long as the
  detection. Lines and a layer should add at most a fifth to it, which `mag`
  meets.
- **A graphics context the browser takes away.** A browser can drop a WebGL
  context, for example with many views in one notebook. The page does not handle
  that, so its image area would stay blank without a message.
- **Large images in a notebook.** A view of the widget refuses an upload over
  10 MiB, Jupyter's limit for one message, so such an image is loaded from
  Python. Sending it in parts would lift that.
- **A page from a public address.** Chromium lets the HTML element reach the
  server only after its user granted local network access, seen in Chromium 159
  with the address space overridden, not yet from a real public page.
- **One browser in the tests.** The browser tests run Chromium alone; Firefox and
  WebKit are untested.

## Other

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
- **Doc comments the check does not accept yet.** About 1,700 findings in
  `tools/cpp/doc-comments-baseline.txt`, mostly comments without `@brief`
  and parameters without `@param`. Fix a header's, then rewrite the list.
