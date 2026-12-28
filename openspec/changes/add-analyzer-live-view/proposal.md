# Proposal

## Why

The web app is to be the main front end of the Python tools. Today it cannot
show what a script does: the web server makes a session of its own for every
tab, a notebook view learns of a change from Python only through
`widget.refresh()`, and CSV and LaTeX files are written by the page alone.

## What Changes

- **A session reports its changes** with a revision number, and can be used
  from several threads.
- **Live view of Python.** A web server that is handed a script's session lets
  every page work on that session and follow it. It is off by default: without
  a session the app behaves as it does today.
- **A way to wait.** `lsfm_analyzer.server.show(session)` serves, opens the page
  and returns on Ctrl+C.
- **Notebook views follow** a change from Python by themselves.
- **CSV and LaTeX are written by Python.** The page saves what the session
  writes, and a script writes the same files.
- **JupyterLab is tested** by an automated browser run.
- The backlog entry that plans the Qt application's removal goes: the
  application stays.

Non-goals:

- Sharing the view state, such as the selected line, between pages or with
  Python. It comes with the separate view parts.
- Serving other machines or several users. The server stays on `127.0.0.1` with
  one token.
- Splitting the front end into modules.

## Capabilities

### New Capabilities
- `analyzer-live-view`: the front ends follow a session that a script holds,
  and results are exported by the session

### Modified Capabilities
- `analyzer-hosts`: a notebook's views follow a change from Python without
  `refresh`

## Impact

- `python/lsfm_analyzer/`: `session.py`, a new `export.py`, `protocol.py`,
  `server.py`, `widget.py`, `web/viewer.ts` and `static/viewer.js`, tests,
  `README.md`, `BUILD.bazel`
- `.agents/project.toml`: the browser test target runs the JupyterLab test too
- `docs/adr/0104-analyzer-live-view.md`, `docs/adr/README.md`,
  `docs/internal/backlog.md`
- No new dependency: JupyterLab comes with the `jupyter` package the
  development environment already pins.
- Lister terms: `Session`, `BackgroundServer`, `AnalyzerWidget`,
  `lsfm_analyzer`

## Decisions

- One session is shared by handing it to the server,
  `BackgroundServer(session=...)` or `show(session)`; there is no request and no
  command-line option that shares one.
- The session holds a reentrant lock. Each public call takes it, and the request
  handler holds it over one request, so a request never sees half a change.
- Each connection keeps a request handler of its own, so one page's detection
  never supersedes another's.
- A page that follows reads and never detects on its own: it shows what the
  session holds. A page that opens detects where there are no lines, as the
  widget does.
- The server tells the other connections of a change with a header that has no
  `id` and no arrays. The connection whose request made the change is not told.
- LaTeX takes the two sets of matches from the caller, as the page keeps the
  earlier ones itself; a `Matches` therefore holds the matched lines.
- A record: [ADR 0104](../../../docs/adr/0104-analyzer-live-view.md).

## Interfaces

- `Session.revision: int`, `Session.lock` (a context manager),
  `Session.subscribe(listener) -> unsubscribe`.
- `Change(revision, parts, keeps_selection, from_listener)`, exported by `lsfm_analyzer`.
- `Session.csv() -> str`, `Session.latex(before, after) -> str`;
  `Matches.lines`, `(k, 6)`.
- Requests `csv` (answers array `text`, UTF-8) and `latex` (buffers
  `before_values`, `before_lines`, `after_values`, `after_lines`, `float64`;
  answers array `text`). `match_ground_truth` also answers array `lines`,
  `(k, 6)`, so that a page exports the lines that were matched.
- `BackgroundServer(..., session=None)`, `server.show(session=None, *, port,
  allowed_origins, open_browser)`.
