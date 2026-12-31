# Proposal

## Why

A tool of the analyzer can show tables, plots, pictures and marks and can follow
the selection, but the page draws none of it and runs no tool by itself.

## What Changes

- The page draws a tool's table, plot and picture with the tool's controls and
  its marks over the image, also what a script has run.
- A following tool is run again from the page whenever the selection or the
  lines change, until it is stopped.

Non-goals:

- Saving a table or a plot from the page.
- Picking a value of a tool in the image.

## Capabilities

### New Capabilities
- none

### Modified Capabilities
- `analyzer-viewer`: what a tool shows is drawn, and following tools run

## Impact

- `python/lsfm_analyzer/`: new `web/results.ts`; `web/viewer.ts`,
  `static/viewer.js`, `tests/test_browser.py`, `README.md`
- No new dependency, no change of the requests
- Documents: `python/lsfm_analyzer/README.md`
- Lister terms: `lsfm_analyzer`, `tool_results`

## Decisions

- Results are drawn with their tool's controls, so that what made them is beside
  them.
- Marks are drawn on a canvas of their own over the image. Beyond 5,000 they are
  moved with the image while it moves, as drawing 100,000 takes 0.2 s.
- A following tool starts to follow when a person runs it and keeps the values
  of that run, so that a tool that costs time is never run unasked.
