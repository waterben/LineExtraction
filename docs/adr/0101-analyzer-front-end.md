# ADR 0101: The analyzer's front end is one script in a wheel of its own, with two hosts

Status: Accepted; superseded in part by [ADR 0105](0105-analyzer-front-end-bundle.md)
Date: 2026-12-26

## Context

The Line Analyzer is to run on a page of its own, in a notebook and inside other
applications' pages, on the request interface of
[ADR 0100](0100-analyzer-request-interface.md). Building and running the
repository needs no Node, the `lsfm` wheel needs no web framework and no
notebook, and the Qt application's GPL components must not come along. From the
click to the drawn result the front end should not be slower than that
application.

Options considered:

- **A front-end framework and a bundler.** More dependencies to record and
  update, for one view.
- **Compiling the TypeScript while packaging.** Every Bazel build of the wheel,
  and a run from a checkout, would need Node.
- **A front end per host.** The hosts would drift apart.
- **A web framework with routes per operation.** A second contract beside the
  request interface.
- **The package inside the `lsfm` wheel.** Everyone who installs the bindings
  would get a web server and notebook packages.

## Decision

The front end is one TypeScript file, `python/lsfm_analyzer/web/viewer.ts`,
compiled by `tsc` alone to the committed module `static/viewer.js`. A check fails
where the two differ. The module talks to a session through a transport that
carries headers and buffers, and the page, the widget and the HTML element all
use it.

There are two hosts. A `tornado` server listens on `127.0.0.1` only and carries
the requests over a WebSocket, one text message and one uncompressed binary
message per buffer. It opens one only with its token, and from its own page, an
allowed origin or a client that states none; every HTTP request has to name a
loopback host; it takes an image as bytes, never as a path. An `anywidget` widget
carries the same requests over the notebook's messages, with no server and no
port.

The package ships as the MIT wheel `lsfm-analyzer`, pure Python, which requires
`lsfm` of the same version and holds the compiled module and the presets.

## Consequences

- Building and installing need no Node. A change of the front end needs it, to
  compile, and commits both files.
- A new host implements a transport in the script or serves the server's
  messages; the view and the operations stay as they are.
- The token is the only thing between another local user and the server: it is
  never logged or put on a command line. A server for several people or for a
  network needs a new decision.
- The two wheels of one version go together; a release builds both.
- The one script grows with every tool added to the analyzer, and splitting it
  into modules changes what the server serves and the widget loads.
