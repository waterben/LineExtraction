# Proposal

## Why

The Qt Line Analyzer shows the image in ways the web app does not: in color,
through color maps, smoothed or hidden, zoomed to a line, and with arrows of a
chosen color.

## What Changes

- **The image is drawn as chosen:** in its colors, through one of five color
  maps, smoothed, or hidden.
- **The view goes** back to the whole image or to the selected line by a button.
- **Gradient arrows** take a chosen color.

Non-goals:

- Phase arrows and the layers of the quadrature filters, which the bindings do
  not give.
- A choice of a grid behind the image, which the image would cover.

## Capabilities

### Modified Capabilities
- `analyzer-viewer`: how the image is drawn is chosen, and the view goes to the
  image or a line

## Impact

- `python/lsfm_analyzer/session.py`: `has_colors`, `prepared_colors`
- `python/lsfm_analyzer/protocol.py`: request `color_image`, `colored` on
  `prepared_image`
- `python/lsfm_analyzer/web/canvas.ts`, `viewer.ts`, `static/viewer.js`
- `python/lsfm_analyzer/README.md`, `docs/internal/backlog.md`, tests
- No new dependency.

## Decisions

- The colors come in a request of their own, asked for only while `in color` is
  ticked, so that a detection sends no more than before.
- A color map is applied in the fragment shader, so that choosing one asks the
  session for nothing.

## Interfaces

- `Session.has_colors`, `Session.prepared_colors`
- Request `color_image`, answering the array `color_image` of `(h, w, 3)`
