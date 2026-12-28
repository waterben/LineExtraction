# Proposal

## Why

A Python tool of the analyzer can only change lines. The extensions of the Line
Analyzer application also show tables, plots, images and marks, some of them for
the selected line, and a notebook does not load installed tools at all.

## What Changes

- A tool returns lines, a table, a plot, a picture or marks, or a list of these,
  each with a size limit. Only lines are a step.
- A tool can say that it follows the selection. It then changes no lines.
- A session keeps what tools show while the lines are the same, and the requests
  carry it: the answer of `run_tool` and a new `tool_results`.
- The notebook widget adds the tools of installed packages, and a script can.

Non-goals:

- Drawing results on the page, or running a following tool from it.
- Further kinds of values of a tool, such as a point picked in the image.

## Capabilities

### New Capabilities
- none

### Modified Capabilities
- `analyzer-tools`: what a tool returns, following tools, results of a session
  and in requests, installed tools in a notebook
- `analyzer-live-view`: a change of what tools show is reported

## Impact

- `python/lsfm_analyzer/`: new `results.py` and `installed.py`; `tools.py`,
  `session.py`, `protocol.py`, `server.py`, `widget.py`, tests, `README.md`
- `Session.run_tool` returns a tuple, before `None`
- No new dependency
- Documents: `python/lsfm_analyzer/README.md`, `docs/adr/0105-analyzer-tool-results.md`
- Lister terms: `lsfm_analyzer`, `run_tool`, `AnalyzerWidget`

## Decisions

- The kinds are `Table`, `Plot`, `Picture` and `Marks`. The image is called
  `Picture` so that it does not shadow Pillow's `Image`.
- Limits: 32 columns, 50,000 rows and 1,000,000 characters a table; 16 series and
  100,000 points a plot; 16 MiB a picture; 100,000 marks and 1,000 labels; 8
  results and 32 MiB a run.
- A following tool's results are returned and not kept: they belong to the
  selection of whoever ran it, and keeping them would make views on one session
  rerun each other.
