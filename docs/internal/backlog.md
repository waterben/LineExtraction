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

- **`LsdFBW` ignores an angle tolerance set after its construction.** The
  setter `angleThreshold()` and the parameter `angle_th` store the value, but
  `prec_` and `nang_`, which the detection reads, are computed in the
  constructor only (`lsd/lsd_fbw.hpp`). The presets and `DetectorProfile` set
  `angle_th` in this way. After a fix, search its presets again.

- **Edge drawing forgets a second strong neighbor.** When `EsdDrawing` and
  the edge linking and pattern detectors turn to one side of an edge, they mean to keep the pixel on the
  other side as a new start if it is stronger than the one straight ahead
  (`vp > v` in `edge/edge_drawing.hpp`, `edge/edge_linking.hpp` and
  `edge/edge_pattern.hpp`). The comparison comes after the value it needs is
  overwritten, so it is never true for one of the two sides. A fix changes the
  lines of `LsdEL` and `LsdEP`: measure them against the ground truth and
  search their presets again.

## Line Analyzer as a web app

A Python package shows the Line Analyzer in Jupyter, in other web pages and on
its own page: one front end, one Python core on the `lsfm` bindings, and an
adapter per host. It holds no GPL code, unlike `apps/line_analyzer`. The steps
build on each other, and each is one change and one pull request.

It has to be at least as fast as the Qt application from the click to the drawn
result. Both run the same detectors, so every step keeps the conversions around
them small: arrays and buffers instead of one object per line, no copy into
another number format, and no work for a layer or a table row nobody looks at.

- **Front end and hosts.** Detect, tune and inspect in one TypeScript file,
  used by a notebook widget (anywidget), an HTML element and a page of its own.
  WebGL draws the lines and colors the layers, straight from the received
  buffers. The line table builds only the rows in view. The WebSocket sends each
  buffer as its own message, uncompressed: the server's default compression
  doubled the time for a layer.
  The web server listens on the own machine only, asks for a token, checks the
  calling page's address, and takes images as uploads, never as file paths. A
  separate MIT wheel, an example notebook and a still picture for saved
  notebooks belong to it.
- **Line tools.** Edit and freeze lines, line profile, precision and continuity
  optimizer, quivers, and the NFA filter, whose classes in `edge/nfa.hpp` need
  bindings.
- **Remaining detectors.** The application offers 18 variants that the bindings
  lack: ED, ES, Hough, eight quadrature, four phase congruency, SUSAN, RMG and
  RCMG. SUSAN may only come through `lsfm-contrib`.
- **Slow direction layers.** At 2 megapixels the `dir` layer of `LsdEL` and
  `LsdEP` takes about 40 ms to compute and 20 ms to show, about as long as the
  detection. Lines and a layer should add at most a fifth to it, which `mag`
  meets.
- **Evaluation.** Accuracy and the ground truth inspector. Its matching lives
  in the Qt window today and moves into `libs/algorithm` first.
- **3D plot and the Qt application's end.** Once the web version covers what is
  used, decide on removing `apps/line_analyzer`, `third-party/qplot` and
  `third-party/qplot3d`.

## Other

- **The Line Analyzer does not build with `--config=release`.** GCC reports
  `maybe-uninitialized` in `geometry/line.hpp`, reached from
  `ground_truth_inspector.cpp`, and the application treats warnings as errors.
  The documented `bazel run` builds it without optimization.
- **The Line Analyzer spends seconds on dense results.** At 40,000 lines the
  detection takes 50 ms and a run about 8 s: removing the old lines from the
  plot takes over 4 s, and filling the table and the plot over 2 s. Not worth
  fixing if the web version replaces it.
- **Painted patterns do not lie on the surfaces.** `render_textured`
  (`python/lsfm/synthetic/renderer.py`) paints the brick, shingle and grass
  patterns in image space, starting at the bounding box of each face. In a
  stereo pair their lines get the depth of the box's corner, not of the
  surface: 18 of the 47 lines `demo_stereo_reconstruction` keeps are off by
  10 % or more, with a reprojection error near zero. Map the pattern onto the
  face instead.
- **Doc comments the check does not accept yet.** About 1,700 findings in
  `tools/cpp/doc-comments-baseline.txt`, mostly comments without `@brief`
  and parameters without `@param`. Fix a header's, then rewrite the list.
- **Some detectors crash on very small and very wide images.** With a side of 1
  pixel `LsdBurns` and `LsdFBW` can loop forever, and they, `LsdCC` and `LsdCP`
  can segfault. From a width of 32767 the row offsets of `LsdCC`, `LsdCP`,
  `LsdEL` and `LsdEP` overflow their 16 bit (`edge/edge_linking.hpp`,
  `edge/edge_pattern.hpp`, `lsd/lsd_cc.hpp`, `lsd/lsd_cp.hpp`). `lsfm_analyzer`
  refuses both sizes; the library should refuse or handle them itself.
- **Detectors do not check their parameters.** A value of the right type can
  crash or hang a detection: a minimum of 0 pixels (`LsdBurns`, `LsdCC`), no
  or 100 million partitions (`LsdBurns`), a minimum of 65536 pixels, whose
  square overflows (`LsdCC`, `LsdBurns`, `LsdFBW`), segments of one pixel with a
  small split distance (`LsdCC`), a negative split distance (`LsdCC`, `LsdEL`)
  or gap (`LsdEP`), and fine or coarse Hough steps. `lsfm_analyzer` keeps a
  table of bounds for these; the library should check them.
- **Some lines are not numbers.** The `accurate` preset of `LsdCC`, `LsdCP` and
  `LsdEP` gives 3 lines with NaN on `resources/windmill.jpg`, and `LsdEL` and
  `LsdEP` give one at a split distance from 4 to 9.4.
