# Notebooks

The `notebooks` module keeps Jupyter notebooks beside the code: for
exploring data, trying an API, or showing a new reader how the packages fit
together. A notebook here is held to the same rules as the code it uses. It
imports the packages by name, it is committed as source only, and the tests
run it, so one that stops working fails the gate instead of surprising its
next reader.

```bash
make test-notebooks     # run every notebook, top to bottom, in a fresh kernel
make format             # strips outputs and run metadata, with the formatters
```

The tutorials and demos are in `examples/notebooks/`; put new notebooks
beside them. A notebook elsewhere is found too: the tools read every `.ipynb` Git
tracks or would, outside `tools/quality/format-exclusions.txt`.

## Opening one

A notebook runs on the project's own environment, the `.venv` that
`make setup` syncs from `uv.lock`. Its `notebooks` dependency group carries
`ipykernel`, so that environment is a Jupyter kernel without anything else
installed.

- **In VS Code**, open the notebook and pick the `.venv` interpreter as the
  kernel. The development container installs the Jupyter extension.
- **In a browser**, run JupyterLab from the same environment without
  adding it to the lock: `uv run --with jupyterlab jupyter lab examples/notebooks/`.

Because the kernel is the project's environment, the packages under
`python/` and the `le_*` bindings import by name, exactly as their tests import
them, after `make bindings-env` has named both in the `.venv`. A notebook
never edits `sys.path` to reach them.

## Committed without outputs

A notebook is committed as its source alone. Outputs are large, binary when
they are plots, can carry whatever data the notebook read, and make every
run a diff no one reviews. `tools/notebooks/outputs.py` removes them:

- every code cell's outputs and execution count;
- a cell's run metadata: its timings, and whether it was collapsed or
  scrolled;
- the notebook's metadata, except the kernel and the language's name.
  The interpreter's version, widget state and an editor's own keys go.

`make format-notebooks`, part of `make format`, rewrites the notebooks in
place, and the pre-commit hook does the same on commit.
`make format-check-notebooks`, part of `make format-check` and so of the
gate, fails on a notebook that still carries any of it. Ruff formats and
lints the code cells with the Python files; the stripping is the one thing
it does not do.

A result worth keeping does not live in a notebook's outputs. It goes in a
test, if it should stay true, or in a document under `docs/`, if a person
should read it.

## Run by the tests

`make test-notebooks`, part of `make test`, runs each notebook top to
bottom in a fresh kernel, in the notebook's own directory, with a time limit
per cell (`--timeout`, 120 seconds by default). It writes nothing back. A
failing cell fails the target with the notebook's name and the error.

So a notebook has to run from a clean checkout after `make setup`: no data
outside the repository, no network, nothing a person has to do first. A
notebook that does not yet, listed with its reason in
`tools/notebooks/not-run.txt`, is left out of the run; naming it,
`uv run python -m tools.notebooks.execute <path>`, runs it anyway. A
notebook that needs those belongs in `docs/untracked/`, where it is not
committed.
