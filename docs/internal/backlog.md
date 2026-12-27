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

## Line Analyzer as a web app

The package [`lsfm_analyzer`](../../python/lsfm_analyzer/README.md) shows the
Line Analyzer in Jupyter, in other web pages and on its own page: one front end,
one Python core on the `lsfm` bindings, and an adapter per host. It holds no GPL
code, unlike `apps/line_analyzer`, and it detects, tunes, inspects and changes
lines, and runs tools. Each step below adds something the application does beyond
that or closes a gap, and is one change and one pull request.

It has to be at least as fast as the Qt application from the click to the drawn
result. Both run the same detectors, so every step keeps the conversions around
them small: arrays and buffers instead of one object per line, no copy into
another number format, and no work for a layer or a table row nobody looks at.

- **Optimizers and the significance filter.** The precision and continuity
  optimizer and the NFA filter as [tools](../../python/lsfm_analyzer/README.md#tools),
  with a view of the lines before and after, which also takes over freezing lines
  to compare them. The NFA filter's classes in `edge/nfa.hpp` need bindings, and
  so does a search grid for joining lines. A new detection can then run the
  earlier steps again.
- **3D surface, arrows and the full profile.** The image as a 3D surface,
  arrows of the gradient, and the profile of a line along and across it.
- **Profiles, detectors and display.** The sliders of the application's profile
  panel, such as detail and gap tolerance, where the page has presets and single
  parameters only; the detector variants the bindings lack, ED, ES, Hough, eight
  quadrature, four phase congruency, SUSAN, RMG and RCMG; the detectors of
  `lsfm-contrib` as an extension, through which alone SUSAN may come; color
  input; and choices of how the image and the lines are shown.
- **Accuracy and the ground truth inspector.** Its matching lives in the Qt
  window today and moves into `libs/algorithm` first.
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
- **The Qt application's end.** The application is to be removed for licensing,
  with `third-party/qplot` (QCustomPlot, GPL-3.0) and `third-party/qplot3d`. It
  stays in the release that first ships the web version and goes after it.

## Other

- **The `wheel` target builds no wheel.** `python3 -m tools.ci.targets run wheel`
  (`.agents/project.toml`) looks for `py_wheel` rules under the C++ roots alone,
  `libs`, while every wheel is in `//python`, so it finds none. A release is not
  affected: `tools/release/build.sh` searches `//python` too.
- **The Line Analyzer does not build with `--config=release`.** GCC reports
  `maybe-uninitialized` in `geometry/line.hpp`, reached from
  `ground_truth_inspector.cpp`, and the application treats warnings as errors.
  The documented `bazel run` builds it without optimization.
- **The Line Analyzer spends seconds on dense results.** At 40,000 lines the
  detection takes 50 ms and a run about 8 s: removing the old lines from the
  plot takes over 4 s, and filling the table and the plot over 2 s. Not worth
  fixing if the web version replaces it.
- **`setup_york_urban.sh` turns off the certificate check.** When the server's
  certificate cannot be verified, the script downloads the archive again without
  the check. The server leaves out an intermediate certificate, so this is the
  usual case. Stop there and ask for `--file`, or compare a checksum. Its photos
  also differ from those of `setup_york_urban_lines.sh`, and both write to the same
  folder, so the scores in `results.md` come out only with the latter's.
- **Doc comments the check does not accept yet.** About 1,700 findings in
  `tools/cpp/doc-comments-baseline.txt`, mostly comments without `@brief`
  and parameters without `@param`. Fix a header's, then rewrite the list.
