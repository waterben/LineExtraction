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

## Evaluation reports

Some improvements were measured, but their figures are not in this repository's
documents, or not up to date. Each report says what was compared, on which data
and with which command, and shows the values before and after.

- **Results that stand in pull requests alone.** Copy them into reports under
  `evaluation/python/reports/`: the line optimizer without dlib (#52, #53), the
  pairwise matcher and the rotation filter (#117, #127), the color morphological
  gradient (#124), and the scores of the former presets beside the current ones
  (#120, #128, #130).
- **The gain of the color gradient.** `ColorSobelDerivative` has tests but no
  scores. Compare it with the gray gradient on York Urban and Wireframe, in
  `results.md`.
- **The GPU results on `main`.** The measurements and specs of the GPU code are on
  the `cuda` branch alone. Until it is merged, link its
  `evaluation/performance/README.md` from the main README.
- **The LBD report is old.** `lbd_benchmark_report.md` is of March 2026. Run it
  again with today's library, and look at its finding that 11 bands match better
  than the default of 9.
- **The 3D reconstruction benchmark.** Its one stored table,
  `evaluation/evaluation/python/reports/recon_benchmark.csv`, lies in a misplaced
  folder and covers one scene, with mean reprojection errors of hundreds of pixels
  or more. Remove it, find out where the errors come from, and write a report on
  several scenes.
- **The tables of the thesis.** The programs in `evaluation/thesis` are here, but
  not their results. Store the tables with the settings and images they were made
  with, and note where they differ from the thesis.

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
- **Phase arrows and quadrature layers.** The application draws arrows at the
  phase, and at phase and direction, and shows the responses of the quadrature
  detectors, such as energy and phase. The bindings give none of them, so the
  page draws gradient arrows and the layers of `le_lsd` alone.
- **The example generator and the images disagree.**
  `tools/scripts/generate_example_gt.py` writes `example_lines.png`,
  `example_challenge.png` and their ground truth under `resources/datasets`,
  while the repository holds `synthetic_simple.png` and
  `synthetic_challenge.png`, and the Qt application's example buttons read the
  generated files. The ground truth of the two images is committed as
  `resources/*_gt.csv`, which the generator does not write.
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
  `setup_york_urban_lines.sh`, so the scores in `results.md` come out only with
  the latter's.
- **Doc comments the check does not accept yet.** About 1,700 findings in
  `tools/cpp/doc-comments-baseline.txt`, mostly comments without `@brief`
  and parameters without `@param`. Fix a header's, then rewrite the list.
