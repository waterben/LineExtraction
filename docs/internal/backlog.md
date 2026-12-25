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

- **`DetectorProfile` is far from the tuned presets.** The "balanced" presets
  reach an F1 of up to 0.22 on York Urban, the profile adapted to the image at
  most 0.16, mainly because its edge thresholds are much lower and its least
  edge lengths much shorter.
- **The `LSD EL` presets do not suit its variants in the analyzer.** The phase
  congruency, SUSAN, RMG and RCMG edge sources scale their magnitude otherwise,
  so "fast" and "balanced" find only a few lines with them. Give them presets of
  their own, or offer none.

## Line Analyzer as a web app

A Python package shows the Line Analyzer in Jupyter, in other web pages and on
its own page: one front end, one Python core on the `lsfm` bindings, and an
adapter per host. It holds no GPL code, unlike `apps/line_analyzer`. The steps
build on each other, and each is one change and one pull request.

It has to be at least as fast as the Qt application from the click to the drawn
result. Both run the same detectors, so every step keeps the conversions around
them small: arrays and buffers instead of one object per line, no copy into
another number format, and no work for a layer or a table row nobody looks at.

- **Bindings for the first version.** `detect` releases Python's global lock,
  parameters tell their type and description, and lines, edge segment maps and
  line profiles arrive as arrays.
- **Python core.** A package under `python/` with one session per open
  analyzer: image, detector, presets, parameters, lines and layers. It answers
  requests made of a small header and binary buffers, runs without any web
  dependency, and is usable from a script. A session handles one request at a
  time, and drops a detection that a newer one replaces. A buffer leaves the
  session, or is copied, before the next `detect` overwrites it. For display a
  layer goes out as 8 bit, together with the lines; the exact value under the
  pointer is a request of its own. A benchmark compares the session's answer
  with the bare `detect`: at 2 MP, lines and one layer may add at most a fifth.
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
- **The Cayley form of a line through the origin points elsewhere.** For a
  line without momentum, `Line3::cayleyRepresentationFromPluecker`
  (`geometry/line3.hpp`) builds a matrix from two helper vectors that it does
  not normalize, so it is no rotation: the direction (0.6, 0.8, 0) comes back
  as (0.55, 0.83, 0.12). Only a line along an axis survives. For (1, 1, -1)
  the first helper vector is zero.
- **`Plane::angle` for a line does not compile when it is used.** It reads
  `line.n_`, which `Line3` does not have (`geometry/plane.hpp`).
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
- **`FeatureFilter::filterList` with an output list swaps the indices.** It calls
  `filter(matchIdx, queryIdx)`, so it tests another pair than the one it copies.
  Nothing calls it yet.
- **ARPACK++ and SuperLU are unused.** No target links `@arpackpp` or
  `@superlu`. Remove the two modules from `MODULE.bazel` and the
  local registry, their system packages from `containers/packages/ubuntu-cpp.txt`
  and `ARPACKPP_COPTS` from `tools/bazel/copts.bzl`.
