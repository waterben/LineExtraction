#!/usr/bin/env python3
"""A web app of its own made of the analyzer's parts.

``page.html`` puts the detector's settings, the optimizer alone, the lines, the
line table, the quality surface, the profile and the evaluation where it wants
them. This script serves the page and the analyzer's server it talks to, on this
machine only, on a session that holds the given image. What is done on the page
is done in that session, so a script could read it.

Usage::

    python3 -m tools.ci.targets run bindings-env    # once
    PYTHONPATH=python uv run python examples/web_app/app.py [image]

or ``bazel run //examples/web_app:app -- [image]``. It prints the page's
address, which holds the server's token; Ctrl+C ends it.
"""

from __future__ import annotations

import argparse
import contextlib
import os
import threading
from collections.abc import Iterator
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from lsfm_analyzer import Session
from lsfm_analyzer.server import BackgroundServer

_PAGE = Path(__file__).with_name("page.html")


class _Site(ThreadingHTTPServer):
    """A server on this machine that answers ``/`` with the page."""

    page = b""

    def __init__(self) -> None:
        super().__init__(("127.0.0.1", 0), _Page)


class _Page(BaseHTTPRequestHandler):
    server: _Site

    def do_GET(self) -> None:
        found = self.path == "/"
        self.send_response(200 if found else 404)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        if found:
            self.wfile.write(self.server.page)

    def log_message(self, *_: object) -> None:
        pass


@contextlib.contextmanager
def serve(session: Session, port: int = 0) -> Iterator[str]:
    """Serve the app on a session while the block runs.

    :param session: The session the page works on.
    :param port: The port of the analyzer's server, 0 for a free one.
    :return: Yields the page's address, with the token in its fragment.
    """
    # the page's address is known first, for the server has to allow its origin
    site = _Site()
    origin = f"http://127.0.0.1:{site.server_address[1]}"
    with BackgroundServer(port, [origin], session=session) as analyzer:
        page = _PAGE.read_text(encoding="utf-8")
        page = page.replace("{script}", f"{analyzer.url}viewer.js")
        page = page.replace("{socket}", f"ws://127.0.0.1:{analyzer.port}/ws")
        site.page = page.encode("utf-8")
        thread = threading.Thread(target=site.serve_forever, daemon=True)
        thread.start()
        try:
            yield f"{origin}/#token={analyzer.token}"
        finally:
            site.shutdown()
            site.server_close()
            thread.join()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("image", nargs="?", default="resources/windmill.jpg")
    arguments = parser.parse_args()
    path = Path(arguments.image)
    # "bazel run" starts elsewhere; a relative path means where it was called
    base = os.environ.get("BUILD_WORKING_DIRECTORY")
    if base and not path.exists():
        path = Path(base) / path
    session = Session()
    session.load_image(path.read_bytes())
    session.detect()
    with serve(session) as address:
        print(address, flush=True)
        with contextlib.suppress(KeyboardInterrupt):
            threading.Event().wait()


if __name__ == "__main__":
    main()
