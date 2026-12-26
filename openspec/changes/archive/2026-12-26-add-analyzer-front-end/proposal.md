# Proposal

## Why

The web version of the Line Analyzer has its core, `lsfm_analyzer`, but nothing
a person can see or click. The release that follows is to ship a first version
that detects, tunes and inspects in a notebook, inside another tool and on a
page of its own, so that the Qt application can go afterwards.

## What Changes

- One front end, written in one TypeScript file: load an image, choose and
  tune a detector, see the lines and the image layers, pick a line, read the
  line table and the profile across a line.
- A small web server that serves the front end on the own machine and carries
  the request interface over a WebSocket.
- A notebook widget on the same front end, with a still picture for a notebook
  opened without a kernel, and an example notebook.
- The front end as an HTML element that another page can embed.
- An MIT wheel, `lsfm-analyzer`, beside `lsfm`.

Not in this change: line editing, the profile, optimizer, quiver and NFA tools,
the detectors the bindings lack, evaluation, the 3D plot, the detector profile
sliders, removing the Qt application, CUDA, Windows and other Python versions,
logins or a server for several people.

## Capabilities

### New Capabilities

- `analyzer-viewer`: what a person can do in the front end.
- `analyzer-hosts`: the server, the notebook widget, the HTML element and the
  wheel that carry the front end.

### Modified Capabilities

None.

## Impact

- New: `python/lsfm_analyzer/web/`, `static/`, `server.py`, `widget.py`,
  `tools/typescript/`, an example notebook, an architecture decision record.
- Changed: `python/lsfm_analyzer/` (preset file lookup, exports, build),
  `python/BUILD.bazel` (the wheel), `pyproject.toml`, `uv.lock`,
  `tools/bazel/python/` (requirements and lock), `tools/license_check.py`,
  `.agents/project.toml` and `.github/ci.toml` (targets for the TypeScript
  check and the browser tests).
- New dependencies: `tornado` (Apache-2.0) and `anywidget` (MIT) at run time of
  the new wheel only; TypeScript (Apache-2.0) and Playwright (Apache-2.0) for
  development and CI only.
- Documents made stale: `docs/LICENSES.md`, `python/lsfm_analyzer/README.md`,
  `docs/BAZEL.md`, `docs/development/ci.md`, `docs/internal/backlog.md` (the
  step leaves it). `README.md` gains a pointer. The documents of the Qt
  application stay accurate.
- Lister terms: `lsfm_analyzer`, `Line Analyzer`

## Decisions

- The compiled JavaScript is committed beside its TypeScript source and checked
  to reproduce byte for byte, as the repository does with other derived files.
  Building the wheel and running from a checkout then need no Node. Compiling
  at package time would need Node inside the Bazel build.
- `tsc` alone, no bundler and no front-end framework: one source file, one
  output module.
- `tornado` serves HTTP and WebSocket. It is one dependency, already in the
  environment through Jupyter, and compresses no message unless asked.
- The front end sends no new detection while one runs and then sends the latest
  settings, so both hosts drop outdated requests in the same way. The widget
  answers in the order of the messages, without a thread of its own.
- Real-browser tests are few and run as a target of their own, since they need
  a browser installed.
- The front end's build and the two hosts are recorded in an ADR.
- Speed: from the click to the drawn result the page must not be slower than
  the Qt application, measured in headless Chromium and reported, not asserted
  by a test. The page was compared with the application's times measured earlier
  on the same kind of machine: 29 ms against about 160 ms on the windmill, 142 ms
  against about 7,900 ms at 2.2 megapixels.
- Profile balanced: a new package area in two languages, a network server and a
  wheel.
