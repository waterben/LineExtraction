# A web app of the analyzer's parts

[`page.html`](page.html) puts single parts of the
[Line Analyzer](../../python/lsfm_analyzer/README.md#views-on-their-own) where it
wants them: the detector's settings, the optimizer alone, the lines, the line
table, the quality surface, the profile and the evaluation against ground truth.
They share one session, so what is selected in one is what the others show.
[`app.py`](app.py) serves the page and the analyzer's server, on this machine
only. The whole Line Analyzer, rather than a page of its parts, starts with
`bazel run --config=release //python/lsfm_analyzer:app`.

From the repository root:

```bash
python3 -m tools.ci.targets run bindings-env    # once
PYTHONPATH=python uv run python examples/web_app/app.py [image]
```

or `bazel run //examples/web_app:app -- [image]`. Open the address it prints,
which holds the server's token; Ctrl+C ends it. Without an image it takes
`resources/windmill.jpg`.

The parts are HTML elements, so a page of your own uses the ones it needs:

```html
<script type="module" src="http://127.0.0.1:8765/viewer.js"></script>
<lsfm-session url="ws://127.0.0.1:8765/ws?token=TOKEN">
  <lsfm-lines></lsfm-lines>
  <lsfm-tools tools="Optimize position"></lsfm-tools>
</lsfm-session>
```

The server has to be told the page's origin, with `--allow-origin` or the
`allowed_origins` of `BackgroundServer`.
