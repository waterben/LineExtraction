# Proposal

## Why

The lines and the quality surface can be used on their own, the profile of a
line cannot, so a page or notebook of one's own lacks the last picture view.

## What Changes

- **The element `<lsfm-profile>` and the notebook view `ProfileView`** show the
  profile across the selected line, in full with the values along it, or
  numbers of one's own.
- **The place of its cross-section is marked in the views of the lines.**
- The full page draws its profile with the same code.

Non-goals:

- Panels for detectors, tools and evaluation, and an example web app.
- A pending move among the parts.

## Capabilities

### Modified Capabilities
- `analyzer-views`: a view of the profile

## Impact

- `python/lsfm_analyzer/web/`: new `profile.ts`; `viewer.ts`, `parts.ts`,
  `elements.ts`, `link.ts`; `static/viewer.js`
- `python/lsfm_analyzer/`: `views.py`, `README.md`, tests
- No new dependency.
- Lister terms: `ProfileView`, `lsfm-profile`

## Decisions

- The box that asks for the full profile belongs to the host: the full page has
  it beside its tabs, the element and the widget have their own.
- In a notebook the mark of the cross-section is a value of the widget that
  `follow` links, since each widget has a link of its own.

## Interfaces

- `<lsfm-profile full>` with `data`.
- `lsfm_analyzer.views.ProfileView(source, *, offsets, deviation, along, follow,
  full, height)`.
