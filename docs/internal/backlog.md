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

### Defects found while measuring

- **Color edges add less than in the thesis.** The information gain of color over
  gray edges is 0.3 to 2.1 points lower. The code of the thesis release and of the first
  commit, from 2019, does not give the thesis' values, so it takes the images the thesis
  used, or older code, to tell why ([measured](../results/thesis-tables.md)).
## Line Analyzer migration

After the web Line Analyzer release, adapt both apps during the transition so the
web app can become the sole actively developed Line Analyzer.

1. **Share settings, examples, and help.** Keep the existing detector preset source.
   Give built-in tool, preprocessing, and display settings stable IDs and reuse their
   types, units, defaults, ranges, choices, and availability rules across Qt and web.
   Keep host-specific differences explicit. The help topics in `resources/help` are
   shared; generate their setting tables from the definitions, and add illustrations,
   verifying local images in Qt, the wheel, and an offline notebook. Keep shared
   resources independent of optional contrib and Qt plotting dependencies.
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
- **The bindings cannot be built with `--config=release`.**
  `BAZEL_FLAGS=--config=release` fails for `bindings-env`, since
  `tools/bazel/python/bridge.py` passes the flags to `bazel query` too, which does
  not know the config. The reports pass `--compilation_mode=opt` instead.
- **Update Rerun.** The Python and C++ SDKs stand at 0.29.2, and 0.47.0 was
  released on 2026-12-16. The releases in between change the API; 0.34 removed the
  Python `rerun.recording` module, for one
  ([migration guides](https://rerun.io/docs/reference/migration/migration-0-34)).
  Move both SDKs together: `pyproject.toml` with `uv.lock`,
  `tools/bazel/python/requirements.in` with its lock file, the `rerun_sdk` archive
  and its patch in `MODULE.bazel`, `docs/LICENSES.md` and the version in
  [the Rerun guide](../RERUN.md). CI does not build the C++ demo, so build and run
  `//examples/other:rerun_cpp_demo` by hand.
