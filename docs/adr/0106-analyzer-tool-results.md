# ADR 0106: A tool of the analyzer shows results as data of fixed kinds

Status: Accepted
Date: 2026-12-28

## Context

Under [ADR 0102](0102-analyzer-tools.md) a tool returns lines or nothing, so it
cannot show what the Qt application's extensions show: a table, a plot, an image
or marks on the image, some of them following the selected line. The notebook
widget also did not load the tools of installed packages, which the web server
does.

Options considered:

- **A tool returns its own interface**, such as HTML or a Matplotlib figure. It
  would work in one host only, and a page would run or render what it did not
  ship with.
- **A tool returns a picture of its table or plot.** Every host could show it,
  and none could read a value, sort or zoom.
- **A tool returns data of a few kinds, each with a size limit**, which every
  front end draws itself and a script reads as arrays.

## Decision

Besides lines, a tool returns a table, a plot, a picture or marks, or a list of
these. Each kind is checked and limited when it is made, and one run is limited
in the number and bytes of them. Only lines are a step that can be undone. The
session keeps a tool's latest results while the lines are those they were made
of. A tool that says it follows the selection returns no lines, and the session
does not keep its results, which belong to the selection of whoever ran it.

The web server and the notebook widget add the tools of installed packages to
the session they show; a script does so by a call. The behavior is specified in
[the tools spec](../../openspec/specs/analyzer-tools/spec.md).

This widens ADR 0102, whose rule that a tool returns data and never draws
stands.

## Consequences

- A tool brings no front-end code; a new kind of result needs the library, the
  requests and every front end to learn it.
- A front end runs a following tool again itself when the selection or the lines
  change; the session does not call tools on its own.
- Showing a widget imports the installed tool packages, so installing one is
  trusting it in a notebook too.
- The result classes, their limits and the fields of an answer are a contract
  with packages and clients outside this repository.
