# Proposal

## Why

The Qt Line Analyzer lets a person choose how the quality surface is computed and
drawn, how the position optimizer stops and samples, and how the profile plot is
scaled. The web app fixes all of these.

## What Changes

- **The quality surface** takes its values from the Sobel magnitude or the
  detector's `mag` layer, samples by distance or by count, optionally fast, is
  drawn in five styles with a frame, a box or nothing around it, and is looked at
  from either side by a button.
- **`Optimize position`** takes a source, the sampling, stop settings and a
  rotation range from the detector's gradient kernel.
- **The profile plot** hides the deviation and holds its axis on request.

Non-goals:

- BFGS and CG, which only a build with the cppoptlib solver has.
- Qt3D's `No Plot` style, which draws nothing.

## Capabilities

### Modified Capabilities
- `analyzer-viewer`: the surface's values and drawing are chosen, and so is the
  profile plot's

## Impact

- `python/lsfm_analyzer/session.py`: `quality_surface` takes `layer`, `step`,
  `points` and `fast`
- `python/lsfm_analyzer/tools.py`: values of `Optimize position`,
  `ToolView.parameters`
- `python/lsfm_analyzer/protocol.py`: fields of the request `surface`
- `python/lsfm_analyzer/web/`: `surface.ts`, `profile.ts`, `viewer.ts`,
  `parts.ts`, `static/viewer.js`
- `python/lsfm_analyzer/README.md`, tests
- No new dependency.

## Decisions

- The optimizer and the surface keep the linear Sobel magnitude as their default
  source, since a squared magnitude can put the highest mean elsewhere.
- A layer of float64 is read as float32, the precision the optimizer takes.
- Styles and views are drawing alone and ask the session for nothing.

## Interfaces

- `Session.quality_surface(..., layer=None, step=1.0, points=0, fast=False)`
- `ToolView(..., parameters=None)` and `ToolView.parameters`
