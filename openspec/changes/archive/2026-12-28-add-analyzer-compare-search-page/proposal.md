# Proposal

## Why

A script can compare detectors and search a detector's parameters, but a person
at the Line Analyzer page cannot. Both take far longer than a request may, and
the page shows neither which lines are connected nor the edge segments the lines
come from.

## What Changes

- **Comparison and search on the page.** A tab `Compare` runs the ticked
  detectors on the current image and searches the chosen detector's parameters
  against the ground truth, with progress and cancel.
- **Jobs.** Both run beside the requests, on forks of the session, and are
  started, asked about and ended by new operations of the request interface.
- **Edge segments and line graph.** A layer for detectors with a segment map,
  and a switch that draws which lines are connected.

Non-goals:

- Showing what tools return and matching two images. Both are other work.
- Stopping a detection that runs.
- A search on several processes.
- Any change in C++ or in a preset.

## Capabilities

### New Capabilities
- none

### Modified Capabilities
- `analyzer-core`: the edge segments layer, the line graph and jobs
- `analyzer-viewer`: the comparison, the search and the line graph on the page

## Impact

- `python/lsfm_analyzer/`: new `jobs.py` and `web/compare.ts`; `protocol.py`,
  `session.py`, `server.py`, `widget.py`, `comparison.py`,
  `parameter_search.py`, `benchmark.py`, `web/viewer.ts`, the bundle, tests and
  `README.md`
- `docs/adr/`: a record on jobs
- `README.md`: the web analyzer's list
- No new dependency and no C++ change. Everything new is MIT.
- Lister terms: `lsfm_analyzer`, `RequestHandler`, `line_graph`

## Interfaces

What each task builds, by its number in `tasks.md`.

- 1.1: `Jobs.compare`, `Jobs.search`, `Jobs.cancel`, `RequestHandler.close` and
  the operations `start_comparison`, `start_search`, `search_space`, `job` and
  `cancel_job`.
- 1.2: the layer `edge_segments`, `Session.line_graph()` giving `LineGraph`, and
  the operation `line_graph`.
- 2.1: the tab `Compare` and the switch `line graph`.

## Decisions

- Long work runs on a thread of the host and the page polls it, so no transport
  needs a message nobody asked for.
- A request handler holds one job, so a front end cannot pile up work.
- The line graph is off at first and is built only when asked for, since on a
  large image with very many lines it takes about half a second.
- The new views are a module of their own with small hooks in the viewer, since
  other work changes the viewer at the same time.
