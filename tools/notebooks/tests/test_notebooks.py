"""The notebook tooling: what stripping removes and keeps, and that running a
notebook reports the cell that failed."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from tools.notebooks import execute, outputs


def run_notebook() -> dict[str, Any]:
    return {
        "cells": [
            {"cell_type": "markdown", "metadata": {}, "source": ["# Title"]},
            {
                "cell_type": "code",
                "execution_count": 3,
                "metadata": {"execution": {"iopub.status.idle": "x"}, "tags": ["keep"]},
                "outputs": [
                    {"output_type": "stream", "name": "stdout", "text": ["hi"]}
                ],
                "source": ["print('hi')"],
            },
        ],
        "metadata": {
            "kernelspec": {"name": "python3", "display_name": "Python 3"},
            "language_info": {"name": "python", "version": "3.12.7"},
            "widgets": {"state": {}},
        },
        "nbformat": 4,
        "nbformat_minor": 5,
    }


def test_strip_removes_what_a_run_leaves_and_keeps_the_rest() -> None:
    stripped, changed = outputs.strip(run_notebook())
    assert changed
    code = stripped["cells"][1]
    assert code["outputs"] == []
    assert code["execution_count"] is None
    assert code["metadata"] == {"tags": ["keep"]}
    assert code["source"] == ["print('hi')"]
    assert stripped["cells"][0] == run_notebook()["cells"][0]
    assert stripped["metadata"] == {
        "kernelspec": {"name": "python3", "display_name": "Python 3"},
        "language_info": {"name": "python"},
    }


def test_a_stripped_notebook_needs_nothing_more() -> None:
    stripped, _ = outputs.strip(run_notebook())
    assert outputs.strip(stripped) == (stripped, False)


def test_strip_leaves_its_input_alone() -> None:
    given = run_notebook()
    outputs.strip(given)
    assert given == run_notebook()


def test_dumps_writes_what_jupyter_writes() -> None:
    notebook = {"cells": [], "metadata": {"b": 1, "a": "ü"}, "nbformat": 4}
    text = outputs.dumps(notebook)
    assert text.endswith("}\n")
    assert '\n "cells": [],\n' in text
    assert '"b": 1,\n  "a": "ü"' in text
    assert json.loads(text) == notebook


def test_excluded_paths_are_left_alone() -> None:
    exclusions = ["tests/fixtures/"]
    assert outputs.is_excluded("tests/fixtures/run.ipynb", exclusions)
    assert not outputs.is_excluded("tests/fixtures-other/run.ipynb", exclusions)
    assert not outputs.is_excluded("notebooks/run.ipynb", exclusions)


def write(path: Path, *sources: str) -> Path:
    cells: list[dict[str, Any]] = [
        {"cell_type": "markdown", "metadata": {}, "source": "# A notebook"}
    ]
    cells += [
        {
            "cell_type": "code",
            "execution_count": None,
            "metadata": {},
            "outputs": [],
            "source": source,
        }
        for source in sources
    ]
    notebook = {
        "cells": cells,
        "metadata": {"kernelspec": {"name": "python3", "display_name": "Python 3"}},
        "nbformat": 4,
        "nbformat_minor": 4,
    }
    path.write_text(outputs.dumps(notebook), encoding="utf-8")
    return path


def test_a_notebook_that_runs_reports_nothing_and_is_not_rewritten(
    tmp_path: Path,
) -> None:
    path = write(tmp_path / "ok.ipynb", "from pathlib import Path", "x = 1 + 1")
    before = path.read_text(encoding="utf-8")
    assert execute.run(path) is None
    assert path.read_text(encoding="utf-8") == before


def test_a_failing_cell_is_reported(tmp_path: Path) -> None:
    path = write(tmp_path / "broken.ipynb", "x = 1", "raise ValueError('no greeting')")
    problem = execute.run(path)
    assert problem is not None
    assert "ValueError" in problem
    assert "no greeting" in problem


def test_the_not_run_list_reads_paths_and_ignores_reasons(tmp_path: Path) -> None:
    listed = tmp_path / "not-run.txt"
    listed.write_text(
        "# Notebooks the tests do not run.\n"
        "examples/a.ipynb  # needs a download\n\n"
        "examples/b.ipynb\n",
        encoding="utf-8",
    )
    assert execute.not_run(listed) == {
        Path("examples/a.ipynb"),
        Path("examples/b.ipynb"),
    }


def test_an_absent_not_run_list_leaves_nothing_out(tmp_path: Path) -> None:
    assert execute.not_run(tmp_path / "absent.txt") == set()
