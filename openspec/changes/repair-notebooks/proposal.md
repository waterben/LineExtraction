# Proposal

## Why

Nine of the fourteen notebooks under `examples/notebooks/` stop with an error, so
a reader who follows the tutorials gets stuck, and the tests leave them out
(`tools/notebooks/not-run.txt`). They call classes that moved to the contrib
modules, call bindings in ways these no longer support, or need images a fresh
checkout does not have.

## What Changes

- The notebooks take `LsdFGioi` and `LsdEDLZ` from `le_lsd_contrib`, and
  `SusanGradient`, `RCMGradient` and `RCMGradientColor` from
  `le_imgproc_contrib`, and their text says so.
- `tutorial_4_algorithm` lists the detector ids through the enum's `__members__`
  and gives `PrecisionOptimize` the 32-bit magnitude it needs;
  `tutorial_7_3d_geometry` reads `Line3.cayley` as the property it is, and its
  Rerun cells log the colors and the point that Rerun rejects with a warning today.
- Tutorials 1 to 3 work on the images in `resources/` and on noise that
  `le_imgproc.GaussianNoiseOperator` adds to them. Tutorial 1 still shows how to
  reach the downloaded datasets, and says so where one is missing.
- `demo_stereo_reconstruction` renders a stereo pair of the synthetic church, with
  known cameras, unless the reader picks a downloaded Middlebury scene.
- `tools/notebooks/not-run.txt` lists no notebook anymore, so `make test-notebooks`
  runs all fourteen.

Non-goals: changing a library, a binding or the `lsfm` package; adding a dataset to
the repository; rewriting how the notebooks find the bindings; notebooks that
already run.

## Question

Can every notebook run from a fresh checkout and still teach what it taught? The
answer counts as yes when `make test-notebooks` runs all fourteen with an empty
`tools/notebooks/not-run.txt` and no dataset downloaded, every section of the nine
is still there, and the stereo demo's rendered pair gives a reconstruction whose
median depth agrees with the scene's to 10 %.

## Impact

- Code: the nine notebooks in `examples/notebooks/`, `tools/notebooks/not-run.txt`.
- No new dependency. Notebooks are not part of the MIT core, so they may import the
  contrib modules.
- Documents made stale: `docs/JUPYTER.md` (the modules and images of the notebooks),
  `docs/internal/backlog.md` (the item goes).
- Staying accurate: `docs/development/notebooks.md`, `examples/README.md`,
  `resources/README.md`, `docs/RERUN.md`, `README.md`.
- Lister terms: `not-run.txt`, `MDB`, `BSDS500`, `le_lsd_contrib`, `le_imgproc_contrib`

## Decisions

- No image of BSDS500 or Middlebury enters the repository: BSDS500 allows
  non-commercial use only and Middlebury states no license (`docs/LICENSES.md`). The
  images already in `resources/` and a rendered scene take their place, so no
  notebook has to leave the repository either.
- The stereo demo's default is fixed to the rendered pair rather than chosen by what
  is on disk, so it does the same on every machine.
- The rendered pair is 1280 x 960 at a focal length of 1000 px, with a baseline of one
  scene unit, written as 100 world units: the demo's thresholds expect a scene some
  thousand units away. With a shorter baseline or a smaller image, the SIFT check of
  the camera pose found too few points to recover the direction of the shift.
- The scene's depth in the question above is the distance from the camera to the center
  of the church, 1200 world units. The rebuilt lines have a median of 1150, 4 % off.
  Against the median of all rendered pixels, or the true depth at the same lines, it
  is 11 %, because the painted patterns lie at a wrong depth (D-001).
- Noise is added in the notebook with a fixed level but no fixed seed, because the
  operator takes none; the text makes no claim that depends on one draw.
- Profile balanced: the tier's own; the changes are simple calls, but the stereo demo
  needs judgment.
