# Proposal

## Why

The Line Analyzer application offers 27 detectors, sets them with profile
sliders, reads color images for one of them and lets a person choose how lines
are drawn. The web version has 7 detectors, gray input and one way of drawing,
so it cannot replace the application yet.

## What Changes

- **Detectors.** Every detector of the application, in double precision. Twenty
  four are MIT and built in: the seven there are, `LsdED`, `LsdES`, `LsdHough`
  and fourteen `LsdEL` variants (eight quadrature, four phase congruency, RMG
  and RCMG). The variant types move from the application into `libs/lsd`.
- **Contrib detectors.** `LsdFGioi`, `LsdEDLZ` and `LsdEL SUSAN` come with
  `lsfm-contrib`, which declares them as entry points. A session takes added
  detectors, and the web server adds the installed ones. SUSAN gets an extension
  module of its own, `le_lsd_susan`.
- **Color input.** A session keeps a color image's colors for `LsdEL RCMG`.
- **Profiles.** The four profile sliders, the two factors, `Auto from image`
  with the image's properties, apply and reset.
- **Display.** Line color, hiding the lines, normals with their length, marks
  at start and end, and a grid.

Non-goals:

- `LsdEDTA`, which the application has only when built with MSVC.
- Showing the color image: the page keeps showing the prepared gray image.
- The application's color maps, hiding the image, interpolating the shown image
  and axis labels.
- Single precision variants of the new detectors, and presets for `LsdED`,
  `LsdES` and `LsdHough`, which have none in the application either.
- Releasing Python's lock in the third-party contrib detectors.
- Changing what the Qt application does; its sources change only where the
  variant types moved.

Depends on the change `add-analyzer-quality-views`.

## Capabilities

### New Capabilities
- none

### Modified Capabilities
- `analyzer-core`: the detectors, added detectors, color input, profiles
- `analyzer-viewer`: detector choice, profile sliders, display choices, grid
- `analyzer-hosts`: installed detectors in the web server, and what
  `lsfm-contrib` declares

## Impact

- `libs/lsd/`: `lsd_el_variants.hpp` (MIT) and `lsd_el_susan.hpp` (contrib),
  their tests and `BUILD.bazel`; bindings, the new module `le_lsd_susan`
- `libs/imgproc/`: the phase congruency headers bound the number of scales
- `libs/algorithm/python/`: `PresetStore.carry_over`
- `apps/line_analyzer/`, `evaluation/python/`: include the moved types
- `python/lsfm_analyzer/`: `session.py`, `protocol.py`, `server.py`,
  `benchmark.py`, `web/viewer.ts` and `static/viewer.js`, tests, `README.md`
- `python/BUILD.bazel`, `python/CONTRIB_NOTICES.txt`, `tools/license_check.py`
- No new external dependency. Every new core target is MIT; the new contrib
  targets are tagged `contrib`.
- Documents made stale: `libs/lsd/README.md`, `libs/lsd/python/README.md`,
  `libs/imgproc/README.md`, `libs/algorithm/python/README.md`,
  `python/lsfm_analyzer/README.md`, `evaluation/python/README.md`,
  `docs/LICENSES.md`, `docs/BAZEL.md`, `third-party/contrib/README.md`,
  `docs/adr/README.md`, `docs/internal/backlog.md`
- Lister terms: `lsfm_analyzer`, `DETECTORS`, `ElVariants`, `el_variants`,
  `le_lsd`, `le_lsd_contrib`, `lsfm-contrib`, `PresetStore`, `AnalyzerWidget`

## Interfaces

What each task builds, by its number in `tasks.md`.

- 1.1: `lsd/lsd_el_variants.hpp` holds `ElVariants` as the application's
  `el_variants.hpp` does, `USE_PERIODIC_FFT` included, without `Susan` and
  without including a contrib header. `lsd/lsd_el_susan.hpp` holds the SUSAN
  type, in the target `lib_lsd_susan`, tagged `contrib`, which needs
  `lib_imgproc_susan` and not `lib_lsd_contrib`. The application's header and
  its target `:el_variants` go.
- 1.2, 1.3: `le_lsd.LsdED_f64`, `LsdES_f64`, `LsdHough_f64`, `LsdEL<X>_f64` with
  `<X>` of `QfstOdd`, `SqOdd`, `SqfOdd`, `SqlgfOdd`, `QfstEven`, `SqEven`,
  `SqfEven`, `SqlgfEven`, `Pclg`, `Pcsq`, `Pclsq`, `Pclsqf`, `Rmg`, `Rcmg`.
  Their `detect` releases the lock and raises `ValueError` for an array that is
  not `uint8` with one channel, three for `LsdELRcmg_f64`. The edge source
  detectors have `segment_map` like `LsdEL`.
- 1.5: `PresetStore.carry_over(params, source, target)` takes and returns the
  list of `name`/`value` dicts that `DetectorProfile.to_params` gives.
- 2.1: `DETECTORS` holds the 24 built-in names: `LsdBurns`, `LsdCC`, `LsdCP`,
  `LsdEL`, `LsdEP`, `LsdFBW`, `LsdHoughP`, `LsdED`, `LsdES`, `LsdHough`,
  `LsdEL QFSt Odd`, `SQ Odd`, `SQF Odd`, `SQLGF Odd`, the four `Even` ones,
  `LsdEL PCLG`, `PCSQ`, `PCLSq`, `PCLSqf`, `RMG` and `RCMG`, spelled as the
  preset file does. `Session.add_detector(name, factory)` takes a callable that
  gives a `le_lsd.LsdBase_f64`; `Session.detectors` lists built-in and added
  names. `Session.presets` and `Session.has_profile` describe the chosen one;
  the requests `detector` and `set_detector` answer `presets` and `profile`.
- 2.2: the server adds the entry points of the group
  `lsfm_analyzer.detectors` to each connection's session, as it adds tools.
- 2.3: `Session.reads_color`, also answered as `color`. An RGB array or a color
  file keeps its colors; scale, noise and blur apply to them when a color
  detector first needs them, and the result is kept until the image or the
  settings change.
- 2.4: `Session.suggest_profile()` gives `contrast`, `noise_level`,
  `edge_density`, `dynamic_range`, `detail`, `gap_tolerance`, `min_length`,
  `precision`, `contrast_factor` and `noise_factor` of the prepared gray image;
  `Session.apply_profile(detail=50, gap_tolerance=50, min_length=50,
  precision=50, contrast_factor=1, noise_factor=1)` sets the parameters. The
  requests have the same names. Sliders are 0 to 100, the contrast factor 0.1
  to 2, the noise factor 0.5 to 2; outside is refused. A detector has a profile
  where the part of its name before a space is one `le_algorithm` knows.
- 3.2: the profile controls sit in a section of the tab `Detect` that is closed
  at first; the image's properties are asked for while it is open.
- 3.3: line color (`#ffb000` at first) for lines, normals and marks; switches
  `lines` (on), `normals`, `marks` (off); normal length 1 to 99, 10 at first.
- 3.4: a switch `grid`, off at first: lines every 1, 2 or 5 times a power of
  ten image pixels, at least 50 screen pixels apart, over the image and under
  the arrows and lines.
- 4.1: `le_lsd_susan.LsdELSusan_f64`, a `le_lsd.LsdBase_f64`; `detect` keeps the
  lock.
- 4.2: entry points of `lsfm-contrib` in the group `lsfm_analyzer.detectors`:
  `LsdFGioi`, `LsdEDLZ` and `LsdEL SUSAN`, each naming its `_f64` class.

## Decisions

- The variant types live in `libs/lsd`, because the bindings must not depend on
  the application, and SUSAN apart from them, because the core must not reach
  contrib code.
- SUSAN's detector is an extension module of its own: linked into
  `le_lsd_contrib` it would put research-only code under the AGPL's terms.
- Contrib code plugs in by entry points and `add_detector`, as tools do; the MIT
  packages never import it. Task 2.2 writes this as
  `docs/adr/0103-analyzer-detectors.md`.
- Installing `lsfm-contrib` is the choice to use it: the server then offers its
  detectors without a further switch.
- Only `LsdEL RCMG` reads color. Every other detector, the layers of the input,
  the tools and the profiles read the gray image as before, so no result of
  today changes. A gray image is refused for it, as in the application.
- A profile is applied by a button, as in the application, and sets the names
  the detector has. For an `LsdEL` variant it carries the values over to the
  variant's balanced preset and leaves `grad_kernel_size` alone: the profile
  means the Sobel kernel, and would shrink a quadrature filter to 3.
- Display choices start as the page looks today and are not stored.
- `third-party/contrib/README.md` lies on a path where the project stops a
  run for a person, so its edit is the last task.
- Speed: the detectors are the same C++ classes, their `detect` releases the
  lock, and lines leave in one array. The benchmark times all 24.
- Profile balanced: many bindings and one extension point across libraries,
  session, server and page, each on an established pattern.
