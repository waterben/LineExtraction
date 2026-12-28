# ADR 0102: A tool of the analyzer returns data and never draws

Status: Accepted; extended by [ADR 0105](0105-analyzer-tool-results.md)
Date: 2026-12-27

## Context

The analyzer is to take further work on its lines, the first being to flip
them, without its core or its front end growing with each. A tool has to work
for a script, a notebook and the web server alike, on the request interface of
[ADR 0100](0100-analyzer-request-interface.md), and its result has to be a step
that can be undone. The front end is one script that the server serves and the
widget loads, [ADR 0101](0101-analyzer-front-end.md). The server is for one
person on their own machine, and what reaches it over a WebSocket is data.

Options considered:

- **A tool draws its own controls and results**, with a notebook's widgets or
  with code for the page. It would work in one host only, and the page would
  run code it did not ship with.
- **A tool is uploaded by a request**, as source or as a serialized object.
  Whoever holds the server's token would run any code on the machine.
- **A tool declares its values and returns lines**, and it is added where
  Python already runs: in the kernel or script that holds the session, or by an
  installed package.

## Decision

A tool is a Python class with a name, described values and a `run` function
that reads a read-only view of the session and returns lines or nothing. It
returns data and never draws: a front end builds a tool's controls from the
descriptions of its values, and shows its result as it shows any lines.

A tool is added to a session from Python, or found by the web server among the
installed packages' entry points of the group `lsfm_analyzer.tools`. No request
carries a tool or other code to run; a request names a tool the session has
and gives it values.

## Consequences

- One tool works in every host, and a new one needs no change to the front end
  as long as its values are numbers, whole numbers, switches and choices and its
  result is lines.
- A tool that has to show something else, such as a plot, an image or a table,
  or to take another kind of value, such as a point picked in the image, needs
  the tool's description or result widened, and the front end with it.
- Installing a package is trusting it: its tools run in the server with the
  rights of the person who started it.
- The names of the descriptions, the fields of a listed tool and the entry
  points group are a contract with packages outside this repository.
