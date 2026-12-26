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

## Line Analyzer as a web app

The package [`lsfm_analyzer`](../../python/lsfm_analyzer/README.md) shows the
Line Analyzer in Jupyter, in other web pages and on its own page: one front end,
one Python core on the `lsfm` bindings, and an adapter per host. It holds no GPL
code, unlike `apps/line_analyzer`, and it detects, tunes and inspects. Each step
below adds something the application does beyond that or closes a gap, and is
one change and one pull request.

It has to be at least as fast as the Qt application from the click to the drawn
result. Both run the same detectors, so every step keeps the conversions around
them small: arrays and buffers instead of one object per line, no copy into
another number format, and no work for a layer or a table row nobody looks at.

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
- **Detector profiles.** The application's profile panel sets a detector's
  parameters from a few sliders such as detail and gap tolerance. The page has
  presets and single parameters only.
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
- **Evaluation.** Accuracy and the ground truth inspector. Its matching lives
  in the Qt window today and moves into `libs/algorithm` first.
- **3D plot and the Qt application's end.** The application is to be removed for
  licensing, with `third-party/qplot` (QCustomPlot, GPL-3.0) and
  `third-party/qplot3d`. It stays in the release that first ships the web
  version and goes after it.

## Other

- **The `wheel` target builds no wheel.** `python3 -m tools.ci.targets run wheel`
  (`.agents/project.toml`) looks for `py_wheel` rules under the C++ roots alone,
  `libs`, while every wheel is in `//python`, so it finds none. A release is not
  affected: `tools/release/build.sh` searches `//python` too.
- **The Line Analyzer does not build with `--config=release`.** GCC reports
  `maybe-uninitialized` in `geometry/line.hpp`, reached from
  `ground_truth_inspector.cpp`, and the application treats warnings as errors.
  The documented `bazel run` builds it without optimization.
- **A detector cannot be written in Python.** The bindings of `LdBase` and
  `LsdBase` (`libs/lsd/python/src/lsd_binding.cpp`) carry the code that lets a
  Python class override `detect`, but no constructor, so creating such a class
  raises a `TypeError`. Add `py::init`, with a test, or drop the unused code.
- **Python parameter values change their type without notice.**
  `le_imgproc.Value(2**40)` and `Value(np.float32(1.5))` become `Value(true)`,
  because the bool constructor takes what the others refuse. `get_value` answers
  an unknown name with 0.0 instead of an error. `es_use_dir` is a yes or no
  parameter that calls itself an integer and refuses `set_bool`.
- **The le_lsd README has samples that fail.** `libs/lsd/python/README.md` passes
  thresholds such as `th_low=10`, but they lie between 0 and 1, so the sample
  raises a `RuntimeError`.
- **The `LsdFBW` flag for a precise angle does the opposite.** The header says
  that `FBW_PATAN` selects the precise `atan2` (`lsd/lsd_fbw.hpp`), but with it
  the detector calls `cv::fastAtan2`, and without it `std::atan2`. The le_lsd
  README calls the flag "pattern analysis". Decide which one is meant.
- **`Mean` samples a segment without a direction.** For an empty segment, such as
  `trim2Box` returns for a line outside the box, `Mean` and `MeanSampled`
  (`imgproc/mean.hpp`) answer with the pixel at (0, 0), where `FastMean` finds no
  sample. `line_profile` in le_geometry checks for it itself.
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
- **Some lines are not numbers.** On `resources/windmill.jpg`, `LsdEL` and
  `LsdEP` give a line with NaN at some split distances from 4 to 9.4.
- **Two layers of `LsdBurns` lose areas.** `getArea` (`lsd/lsd_burns.hpp`) clears
  the partition maps where it collects an area, so `pmap` and `spmap` show only
  part of the image, or nothing on a simple one.
