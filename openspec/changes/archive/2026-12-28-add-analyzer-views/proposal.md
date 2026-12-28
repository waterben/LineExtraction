# Proposal

## Why

The web app shows the analyzer only as a whole. A person who builds their own
workflow needs single parts, such as the lines or the 3D surface, in a page or a
notebook of their own.

## What Changes

- **The page code is split into modules** that the parts and the full page
  share.
- **Elements `<lsfm-session>`, `<lsfm-lines>` and `<lsfm-surface>`** show single
  parts of one session, linked by the selected line, or numbers of one's own.
- **Notebook views `LineView` and `SurfaceView`** do the same in a notebook.
- **A lost WebGL context is made again**, with what the view showed.

Non-goals:

- A profile view, which is a change of its own.
- Panels for detectors, tools and evaluation, and an example web app.
- A pending move among the parts: nothing of them makes one yet.
- Rebuilding the full page on the parts' session link. It keeps its own state.

## Capabilities

### New Capabilities
- `analyzer-views`: single parts of the front end show a session or numbers, in
  a page or a notebook

## Impact

- `python/lsfm_analyzer/web/`: `viewer.ts` split into `transport.ts`,
  `canvas.ts`, `geometry.ts`, `latest.ts`, `controls.ts`, `surface.ts`, and new
  `link.ts`, `parts.ts`, `elements.ts`; `static/viewer.js`
- `python/lsfm_analyzer/`: new `views.py`, `widget.py` (a shared base),
  `BUILD.bazel`, `README.md`, tests
- `docs/adr/0107-analyzer-views.md`, `docs/adr/README.md`
- No new dependency.
- Lister terms: `viewer.ts`, `lsfm-analyzer`, `LineView`, `SurfaceView`

## Decisions

- [ADR 0107](../../../docs/adr/0107-analyzer-views.md): parts share a link to a
  session.
- `lsfm-surface` offers no pending move, and `lsfm-lines` moves a line by
  dragging it, which is a step at once.
- A view of numbers in Python gets its lines' normals from their direction where
  the rows have none.
- A lost context is replaced by a new canvas element, at most every ten seconds
  without the pointer, so that views that evict each other do not loop.

## Interfaces

- `<lsfm-session url>` with `load`, `detect`, `request`, `select`, `selected`,
  `lines` and the events `lsfm-detect`, `lsfm-select`.
- `<lsfm-lines layer arrows>` and `<lsfm-surface>`, each with `data`.
- `lsfm_analyzer.views.LineView(source, lines=None, *, follow, layer, arrows,
  height)` and `SurfaceView(source, *, follow, shift, rotation, height)`.
