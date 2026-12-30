"""The notebook widget in a running JupyterLab.

A server of its own is started on a new notebook, and a browser runs the cells
as a person does. Like the browser tests, it needs a Chromium that Playwright
finds and the bindings, and runs only with ``LSFM_BROWSER_TESTS=1``, which
``make test-browser`` sets.
"""

from __future__ import annotations

import json
import os
import re
import secrets
import socket
import subprocess
import sys
import time
from collections.abc import Callable, Iterator
from pathlib import Path
from typing import Any
from urllib.error import URLError
from urllib.parse import urlsplit
from urllib.request import urlopen

import numpy as np
import pytest
from PIL import Image

if os.environ.get("LSFM_BROWSER_TESTS") != "1":
    pytest.skip("LSFM_BROWSER_TESTS=1 runs the browser tests", allow_module_level=True)

from playwright.sync_api import Locator, Page, expect, sync_playwright

#: How long a kernel may take to start and run a cell, in milliseconds.
_TIMEOUT = 60_000

#: The cells of the notebook: show the widget, then change its session.
_CELLS = (
    """\
import numpy as np
from lsfm_analyzer.widget import AnalyzerWidget

pixels = np.full((240, 320), 40, dtype=np.uint8)
pixels[30:200, 40:180] = 200
pixels[60:120, 210:290] = 130
widget = AnalyzerWidget(pixels)
print("shown", len(widget.lines))
widget""",
    """\
pixels[150:220, 220:300] = 235
widget.session.load_image(pixels)
widget.session.set_detector("LsdEL")
print("changed", len(widget.session.detect()))""",
    """\
widget.session.move_line(0, shift=3.0)
print("moved", widget.session.lines[0, :2].round(1).tolist())""",
    """\
import ipywidgets
from lsfm_analyzer.views import LineView, SurfaceView

lines = LineView(widget.session, height=300)
surface = SurfaceView(widget.session, follow=lines)
print("parts", len(lines.lines))
ipywidgets.HBox([lines, surface])""",
    """\
lines.selected = 1
print("followed", surface.selected)""",
    """\
large = AnalyzerWidget()
print("empty", large.lines)
large""",
    """\
print("loaded", large.session.image.shape)""",
)


def _notebook(path: Path) -> None:
    cells: list[dict[str, object]] = [
        {
            "cell_type": "code",
            "execution_count": None,
            "id": f"cell-{number}",
            "metadata": {},
            "outputs": [],
            "source": source,
        }
        for number, source in enumerate(_CELLS)
    ]
    kernel = {"name": "python3", "display_name": "Python 3", "language": "python"}
    content = {
        "cells": cells,
        "metadata": {"kernelspec": kernel},
        "nbformat": 4,
        "nbformat_minor": 5,
    }
    path.write_text(json.dumps(content), encoding="utf-8")


def _stop(server: subprocess.Popen[bytes]) -> None:
    """End the server, by force where it does not end by itself.

    Its kernel ends with it, since a kernel watches the process that started it.
    """
    server.terminate()
    try:
        server.wait(10)
    except subprocess.TimeoutExpired:
        server.kill()
        server.wait(30)


@pytest.fixture(scope="module")
def lab(tmp_path_factory: pytest.TempPathFactory) -> Iterator[str]:
    """A JupyterLab on a notebook, with its own settings and no user's.

    :return: The notebook's address, with the server's token.
    """
    home = tmp_path_factory.mktemp("lab")
    _notebook(home / "widget.ipynb")
    with socket.socket() as free:
        free.bind(("127.0.0.1", 0))
        port = free.getsockname()[1]
    token = secrets.token_urlsafe(24)
    environment = {
        **os.environ,
        # the kernel imports what this process does
        "PYTHONPATH": os.pathsep.join(path for path in sys.path if path),
        "JUPYTER_CONFIG_DIR": str(home / "config"),
        "JUPYTER_DATA_DIR": str(home / "data"),
        "JUPYTER_RUNTIME_DIR": str(home / "runtime"),
        "IPYTHONDIR": str(home / "ipython"),
        "JUPYTER_TOKEN": token,  # not on the command line, which all can read
    }
    log = home / "lab.log"
    with log.open("wb") as output:
        server = subprocess.Popen(
            [
                sys.executable,
                "-m",
                "jupyterlab",
                "--no-browser",
                # a container runs the tests as root, which Jupyter refuses
                *(["--allow-root"] if os.geteuid() == 0 else []),
                "--ServerApp.ip=127.0.0.1",
                f"--ServerApp.port={port}",
                "--ServerApp.port_retries=0",
                f"--ServerApp.root_dir={home}",
                "--LabApp.news_url=None",
                "--LabApp.check_for_updates_class="
                "jupyterlab.handlers.announcements.NeverCheckForUpdate",
            ],
            stdout=output,
            stderr=subprocess.STDOUT,
            env=environment,
        )
    try:
        address = f"http://127.0.0.1:{port}"
        deadline = time.monotonic() + 60
        while True:
            assert server.poll() is None, log.read_text()
            try:
                urlopen(f"{address}/api", timeout=5).close()
                break
            except (URLError, ConnectionError):
                assert time.monotonic() < deadline, log.read_text()
                time.sleep(0.2)
        yield f"{address}/lab/tree/widget.ipynb?token={token}"
    finally:
        _stop(server)


@pytest.fixture
def page(lab: str, launch: Callable[[Any], Any]) -> Iterator[Page]:
    with sync_playwright() as playwright:
        browser = launch(playwright)
        opened = browser.new_page(viewport={"width": 1400, "height": 1000})
        opened.set_default_timeout(_TIMEOUT)
        opened.goto(lab)
        yield opened
        browser.close()


def _wait_for_the_kernel(page: Page) -> None:
    """Wait until the notebook is connected to its kernel.

    JupyterLab drops a run before that, and the indicator shows idle earlier.
    """
    deadline = time.monotonic() + _TIMEOUT / 1000
    kernels = f"http://{urlsplit(page.url).netloc}/api/kernels"
    while not any(
        kernel["connections"] and kernel["execution_state"] == "idle"
        for kernel in page.request.get(kernels).json()
    ):
        assert time.monotonic() < deadline, "the notebook got no kernel"
        page.wait_for_timeout(100)


def _run(page: Page, number: int, printed: str) -> Locator:
    """Run a cell as a person does, and wait for what it prints.

    :return: The cell's printed output.
    """
    cell = page.locator(".jp-CodeCell").nth(number)
    cell.locator(".cm-content").click()
    page.keyboard.press("Shift+Enter")
    output = cell.locator(".jp-OutputArea-output", has_text=printed).first
    expect(output).to_be_visible(timeout=_TIMEOUT)
    return output


def test_the_widget_follows_python(page: Page) -> None:
    expect(page.locator(".jp-CodeCell").first).to_be_visible()
    _wait_for_the_kernel(page)
    shown = int(_run(page, 0, "shown").inner_text().split()[1])
    view = page.locator('.jp-CodeCell [data-testid="status"]')
    expect(view).to_have_attribute("data-count", str(shown))

    changed = int(_run(page, 1, "changed").inner_text().split()[1])

    assert changed != shown
    expect(view).to_have_attribute("data-count", str(changed))
    expect(page.locator('[data-testid="detector"]')).to_have_value("LsdEL")

    moved = _run(page, 2, "moved").inner_text()

    page.locator('[data-testid="tab-lines"]').click()
    start = json.loads(moved.removeprefix("moved ").strip())
    row = page.locator('[data-testid="row"][data-line="0"] span')
    expect(row.nth(1)).to_have_text(f"{start[0]:.1f}")
    expect(row.nth(2)).to_have_text(f"{start[1]:.1f}")

    canvas = page.locator('[data-testid="canvas"]')
    before = canvas.bounding_box()
    assert before is not None
    canvas.evaluate("canvas => canvas.getRootNode().host.style.maxWidth = '640px'")
    resized = canvas.bounding_box()
    assert resized is not None and resized["width"] < before["width"]
    page.locator('[data-testid="tab-evaluate"]').click()
    page.locator('[data-testid="show-surface"]').click()
    assert canvas.bounding_box() == resized
    page.locator('[data-testid="split-controls"]').press("ArrowLeft")
    adjusted = canvas.bounding_box()
    assert adjusted is not None and adjusted["width"] == resized["width"] - 16
    expect(view).to_have_attribute("data-count", str(changed))


def test_views_on_their_own_follow_each_other(page: Page) -> None:
    expect(page.locator(".jp-CodeCell").first).to_be_visible()
    _wait_for_the_kernel(page)
    _run(page, 0, "shown")
    count = _run(page, 3, "parts").inner_text().split()[1]
    cell = page.locator(".jp-CodeCell").nth(3)
    canvas = cell.locator('[data-testid="canvas"]')
    expect(canvas).to_have_attribute("data-count", count)

    _run(page, 4, "followed")

    expect(canvas).to_have_attribute("data-selected", "1")
    surface = cell.locator('[data-testid="surface"]')
    expect(surface).to_have_attribute("data-line", "1")


def test_an_upload_over_10_mib_goes_through_the_notebook(
    page: Page, tmp_path: Path
) -> None:
    # uncompressed, so that the file holds more than Jupyter takes in a message
    large = np.zeros((3400, 3400), dtype=np.uint8)
    large[100:2000, 100:3000] = 200
    path = tmp_path / "large.bmp"
    Image.fromarray(large).save(path)
    assert path.stat().st_size > 10 * 1024 * 1024
    expect(page.locator(".jp-CodeCell").first).to_be_visible()
    _wait_for_the_kernel(page)
    _run(page, 5, "empty")
    cell = page.locator(".jp-CodeCell").nth(5)
    status = cell.locator('[data-testid="status"]')
    expect(status).to_have_attribute("data-busy", "false")

    cell.locator('[data-testid="file"]').set_input_files(path)

    expect(status).to_have_attribute("data-count", re.compile("^[1-9]"))
    _run(page, 6, "loaded (3400, 3400)")
    expect(cell.locator('[data-testid="error"]').first).to_have_text("")


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
