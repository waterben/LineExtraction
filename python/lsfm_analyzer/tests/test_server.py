"""Tests for the web server: who it lets in and how requests travel."""

from __future__ import annotations

import asyncio
import http.client
import io
import json
import logging
import os
import signal
import socket
import subprocess
import sys
import threading
from collections.abc import Iterator
from importlib.metadata import EntryPoint
from pathlib import Path
from typing import Any, NamedTuple
from urllib.parse import urlsplit
from urllib.request import url2pathname

import numpy as np
import pytest
from lsfm_analyzer import (
    DETECTORS,
    Change,
    Lines,
    Pair,
    RequestHandler,
    Session,
    Tool,
    ToolView,
    installed,
    server,
)
from PIL import Image
from tornado.httpclient import HTTPClientError, HTTPRequest
from tornado.websocket import WebSocketClientConnection, websocket_connect

_TIMEOUT = 30.0
_ALLOWED = "https://tools.example:8443"

#: The command, with a request that is still running when it is interrupted.
_INTERRUPTED = """
import signal, time
from lsfm_analyzer import RequestHandler, server

answered = RequestHandler.handle

def handle(self, header, buffers=()):
    print("running", flush=True)
    time.sleep(1)
    print("handled", flush=True)
    return answered(self, header, buffers)

# a shell that runs this in the background would have it ignored
signal.signal(signal.SIGINT, signal.default_int_handler)
RequestHandler.handle = handle
server.main(["--port", "0", "--no-browser"])
print("ended", flush=True)
"""


def png_bytes() -> bytes:
    """A small image with a few straight edges."""
    pixels = np.zeros((64, 96), dtype=np.uint8)
    pixels[8:56, 12:60] = 200
    pixels[20:40, 70:90] = 120
    stream = io.BytesIO()
    Image.fromarray(pixels).save(stream, format="PNG")
    return stream.getvalue()


@pytest.fixture
def static_dir(tmp_path: Path) -> Path:
    return tmp_path / "static"


@pytest.fixture
def running(static_dir: Path) -> Iterator[server.BackgroundServer]:
    with server.BackgroundServer(
        port=0, allowed_origins=[_ALLOWED + "/"], static_dir=static_dir
    ) as background:
        yield background


def run(steps: Any) -> Any:
    """Run a coroutine of a test, which must not hang."""
    return asyncio.run(asyncio.wait_for(steps, _TIMEOUT))


async def connect(
    running: server.BackgroundServer,
    *,
    query: str | None = None,
    headers: dict[str, str] | None = None,
    **options: Any,
) -> WebSocketClientConnection:
    if query is None:
        query = f"?token={running.token}"
    request = HTTPRequest(
        f"ws://127.0.0.1:{running.port}/ws{query}",
        headers=headers or {},
        request_timeout=_TIMEOUT,
    )
    return await websocket_connect(request, **options)


async def send(
    connection: WebSocketClientConnection,
    header: object,
    buffers: tuple[bytes, ...] = (),
) -> None:
    await connection.write_message(
        json.dumps({"header": header, "buffers": len(buffers)})
    )
    for buffer in buffers:
        await connection.write_message(buffer, binary=True)


async def receive(
    connection: WebSocketClientConnection,
) -> tuple[dict[str, Any], list[bytes]]:
    text = await connection.read_message()
    assert isinstance(text, str), f"no answer: {connection.close_reason!r}"
    header = json.loads(text)
    buffers = []
    for _ in header["arrays"]:
        buffer = await connection.read_message()
        assert isinstance(buffer, bytes)
        buffers.append(buffer)
    return header, buffers


async def ask(
    connection: WebSocketClientConnection,
    header: object,
    buffers: tuple[bytes, ...] = (),
) -> tuple[dict[str, Any], list[bytes]]:
    await send(connection, header, buffers)
    return await receive(connection)


async def refused(running: server.BackgroundServer, **how: Any) -> int:
    """Try to connect and return the status the server refused with."""
    with pytest.raises(HTTPClientError) as error:
        await connect(running, **how)
    return int(error.value.code)


async def closed_with(connection: WebSocketClientConnection) -> int | None:
    """Wait for the server to close the connection, and return its code."""
    assert await connection.read_message() is None
    return connection.close_code


def get(
    running: server.BackgroundServer,
    path: str,
    *,
    host: str | None = None,
    method: str = "GET",
    headers: dict[str, str] | None = None,
) -> tuple[int, dict[str, str], bytes]:
    connection = http.client.HTTPConnection("127.0.0.1", running.port, timeout=_TIMEOUT)
    try:
        connection.putrequest(method, path, skip_host=True)
        connection.putheader("Host", host or f"127.0.0.1:{running.port}")
        for name, value in (headers or {}).items():
            connection.putheader(name, value)
        connection.endheaders()
        answer = connection.getresponse()
        fields = {name.lower(): value for name, value in answer.getheaders()}
        return answer.status, fields, answer.read()
    finally:
        connection.close()


class TestListen:
    def test_the_server_listens_on_the_loopback_address_only(
        self, running: server.BackgroundServer
    ) -> None:
        assert running.url == f"http://127.0.0.1:{running.port}/"
        # taken if the server had bound every address of the machine
        with socket.socket() as other:
            other.bind(("127.0.0.2", running.port))

    def test_the_page_url_carries_the_token_in_its_fragment(
        self, running: server.BackgroundServer
    ) -> None:
        assert running.page_url == f"{running.url}#token={running.token}"

    def test_every_server_has_a_token_of_its_own(
        self, running: server.BackgroundServer
    ) -> None:
        with server.BackgroundServer(port=0) as other:
            assert other.token != running.token
        assert len(running.token) >= 32

    def test_a_stopped_server_closes_its_connections_and_its_port(self) -> None:
        background = server.BackgroundServer(port=0)

        async def steps() -> None:
            connection = await connect(background)
            await ask(connection, {"op": "detector"})
            await asyncio.to_thread(background.stop)
            assert await closed_with(connection) == 1001
            with pytest.raises(OSError):
                await connect(background)

        try:
            run(steps())
        finally:
            background.stop()

    def test_a_server_stops_after_the_request_that_runs(
        self, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
    ) -> None:
        release = threading.Event()
        started = threading.Event()
        answered = RequestHandler.handle

        def handle(self: RequestHandler, header: Any, buffers: Any = ()) -> Any:
            started.set()
            assert release.wait(_TIMEOUT)
            return answered(self, header, buffers)

        monkeypatch.setattr(RequestHandler, "handle", handle)
        background = server.BackgroundServer(port=0)

        async def steps() -> None:
            connection = await connect(background)
            await send(connection, {"op": "detector"})
            assert await asyncio.to_thread(started.wait, _TIMEOUT)
            stopping = asyncio.create_task(asyncio.to_thread(background.stop))
            assert await connection.read_message() is None
            assert not stopping.done()
            release.set()
            await stopping

        try:
            run(steps())
        finally:
            release.set()
            background.stop()
        assert [r for r in caplog.records if r.levelno >= logging.ERROR] == []

    def test_a_port_in_use_is_an_error_of_the_caller(
        self, running: server.BackgroundServer
    ) -> None:
        with pytest.raises(OSError):
            server.BackgroundServer(port=running.port)


class TestToken:
    @pytest.mark.parametrize(
        "query",
        ["", "?token=", "?token=wrong", "?token=%ff", "?other={token}"],
    )
    def test_a_websocket_without_the_token_is_refused(
        self, running: server.BackgroundServer, query: str
    ) -> None:
        query = query.format(token=running.token)
        assert run(refused(running, query=query)) == 403

    def test_the_token_given_twice_is_refused(
        self, running: server.BackgroundServer
    ) -> None:
        query = f"?token={running.token}&token={running.token}"
        assert run(refused(running, query=query)) == 403

    def test_no_log_holds_the_token(
        self,
        running: server.BackgroundServer,
        monkeypatch: pytest.MonkeyPatch,
        caplog: pytest.LogCaptureFixture,
    ) -> None:
        caplog.set_level(logging.DEBUG)

        def broken(*_: object) -> None:
            raise RuntimeError("broken")

        def unopened() -> None:
            raise RuntimeError("unopened")

        token = f"?token={running.token}"

        async def steps() -> None:
            await refused(running, headers={"Origin": "http://evil.example"})
            await refused(running, headers={"Host": "evil.example"})
            await refused(running, query=token + "%ff")
            # a failure inside the server, with the request that has the token
            monkeypatch.setattr(RequestHandler, "handle", broken)
            connection = await connect(running)
            await send(connection, {"op": "detector"})
            assert await closed_with(connection) == 1011
            # tornado itself logs this one, and by default with the request
            monkeypatch.setattr(server, "Session", unopened)
            connection = await connect(running)
            assert await connection.read_message() is None

        run(steps())
        for method, path in [
            ("GET", "/ws"),  # no upgrade
            ("GET", "/"),
            ("GET", "/nothing"),
            ("POST", "/"),
            ("PUT", "/ws"),
            ("BREW", "/viewer.js"),
        ]:
            get(running, path + token, method=method)
            get(running, path + token, method=method, host="evil.example")
        assert "403" in caplog.text
        assert "broken" in caplog.text
        assert "unopened" in caplog.text
        assert running.token not in caplog.text


class TestOrigin:
    @pytest.mark.parametrize(
        "origin",
        ["http://127.0.0.1:{port}", "http://localhost:{port}", _ALLOWED],
    )
    def test_the_own_and_an_allowed_origin_may_connect(
        self, running: server.BackgroundServer, origin: str
    ) -> None:
        async def steps() -> None:
            headers = {"Origin": origin.format(port=running.port)}
            connection = await connect(running, headers=headers)
            header, _ = await ask(connection, {"op": "detector"})
            assert header["status"] == "ok"

        run(steps())

    @pytest.mark.parametrize(
        "origin",
        [
            "http://evil.example",
            "null",
            "",
            "http://127.0.0.1",
            "http://127.0.0.1:1",
            "https://127.0.0.1:{port}",
            "http://127.0.0.1:{port}.evil.example",
            "http://[::1]:{port}",  # nothing of this server listens there
            "https://tools.example",
        ],
    )
    def test_another_page_is_refused(
        self, running: server.BackgroundServer, origin: str
    ) -> None:
        headers = {"Origin": origin.format(port=running.port)}
        assert run(refused(running, headers=headers)) == 403


class TestHost:
    @pytest.mark.parametrize(
        "host",
        [
            "evil.example",
            "evil.example:{port}",
            "127.0.0.1",
            "127.0.0.1:1",
            "127.0.0.1.evil.example:{port}",
        ],
    )
    @pytest.mark.parametrize("path", ["/", "/viewer.js", "/nothing", "/ws"])
    def test_a_foreign_host_is_refused(
        self,
        running: server.BackgroundServer,
        static_dir: Path,
        host: str,
        path: str,
    ) -> None:
        static_dir.mkdir()
        (static_dir / "index.html").write_bytes(b"page")
        (static_dir / "viewer.js").write_bytes(b"script")
        status, _, body = get(running, path, host=host.format(port=running.port))
        assert status == 403
        assert body not in (b"page", b"script")

    @pytest.mark.parametrize("name", ["127.0.0.1", "localhost", "LocalHost", "[::1]"])
    def test_a_loopback_name_is_taken(
        self, running: server.BackgroundServer, name: str
    ) -> None:
        status, _, _ = get(running, "/", host=f"{name}:{running.port}")
        assert status == 404  # there is no page yet

    def test_a_websocket_that_names_a_foreign_host_is_refused(
        self, running: server.BackgroundServer
    ) -> None:
        headers = {"Host": f"evil.example:{running.port}"}
        assert run(refused(running, headers=headers)) == 403


class TestFiles:
    def test_a_missing_page_is_not_found(
        self, running: server.BackgroundServer
    ) -> None:
        assert get(running, "/")[0] == 404
        assert get(running, "/viewer.js")[0] == 404

    def test_the_page_and_the_script_are_served(
        self, running: server.BackgroundServer, static_dir: Path
    ) -> None:
        static_dir.mkdir()
        (static_dir / "index.html").write_bytes(b"<p>page</p>")
        (static_dir / "viewer.js").write_bytes(b"export {};")
        status, fields, body = get(running, "/")
        assert (status, body) == (200, b"<p>page</p>")
        assert fields["content-type"].startswith("text/html")
        status, fields, body = get(running, "/viewer.js")
        assert (status, body) == (200, b"export {};")
        assert fields["content-type"].startswith("text/javascript")

    def test_no_other_file_is_served(
        self, running: server.BackgroundServer, static_dir: Path
    ) -> None:
        static_dir.mkdir()
        (static_dir / "secret.txt").write_bytes(b"secret")
        for path in ["/secret.txt", "/index.html", "/static/secret.txt"]:
            assert get(running, path)[0] == 404

    def test_the_script_has_cors_headers_for_allowed_origins_only(
        self, running: server.BackgroundServer, static_dir: Path
    ) -> None:
        static_dir.mkdir()
        (static_dir / "index.html").write_bytes(b"page")
        (static_dir / "viewer.js").write_bytes(b"script")
        allow = "access-control-allow-origin"
        _, fields, _ = get(running, "/viewer.js", headers={"Origin": _ALLOWED})
        assert fields[allow] == _ALLOWED
        assert fields["vary"] == "Origin"
        foreign = {"Origin": "http://evil.example"}
        assert allow not in get(running, "/viewer.js", headers=foreign)[1]
        assert allow not in get(running, "/viewer.js")[1]
        assert allow not in get(running, "/", headers={"Origin": _ALLOWED})[1]


class TestRequests:
    def test_an_image_is_uploaded_and_detected(
        self, running: server.BackgroundServer
    ) -> None:
        image = png_bytes()
        session = Session()
        session.load_image(image)
        lines = session.detect()
        assert len(lines) > 0

        async def steps() -> None:
            connection = await connect(running)
            header, _ = await ask(connection, {"op": "load_image"}, (image,))
            assert header == {"status": "ok", "arrays": []}
            request = {"op": "detect", "layers": ["mag"], "id": 7}
            header, buffers = await ask(connection, request)
            assert (header["status"], header["id"]) == ("ok", 7)
            assert [array["name"] for array in header["arrays"]] == ["lines", "mag"]
            received = np.frombuffer(buffers[0], dtype="<f8").reshape(
                header["arrays"][0]["shape"]
            )
            np.testing.assert_array_equal(received, lines)
            assert len(buffers[1]) == 64 * 96

        run(steps())

    def test_messages_are_not_compressed(
        self, running: server.BackgroundServer
    ) -> None:
        async def steps() -> None:
            # a client that offers compression, as browsers do
            connection = await connect(running, compression_options={})
            assert connection.headers is not None
            assert "Sec-Websocket-Extensions" not in connection.headers

        run(steps())

    def test_requests_are_answered_in_their_order(
        self, running: server.BackgroundServer
    ) -> None:
        async def steps() -> None:
            connection = await connect(running)
            await send(connection, {"op": "load_image", "id": 1}, (png_bytes(),))
            await send(connection, {"op": "detect", "id": 2})
            await send(connection, {"op": "detector", "id": 3})
            for expected in (1, 2, 3):
                header, _ = await receive(connection)
                assert (header["id"], header["status"]) == (expected, "ok")

        run(steps())

    def test_every_connection_has_a_session_of_its_own(
        self, running: server.BackgroundServer
    ) -> None:
        async def steps() -> None:
            first = await connect(running)
            second = await connect(running)
            await ask(first, {"op": "load_image"}, (png_bytes(),))
            assert (await ask(first, {"op": "image"}))[0]["status"] == "ok"
            assert (await ask(second, {"op": "image"}))[0]["status"] == "error"

        run(steps())

    def test_a_long_request_holds_up_no_other_connection(
        self, running: server.BackgroundServer, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        release = threading.Event()
        answered = RequestHandler.handle

        def handle(self: RequestHandler, header: Any, buffers: Any = ()) -> Any:
            if header["op"] == "lines":
                assert release.wait(_TIMEOUT)
            return answered(self, header, buffers)

        monkeypatch.setattr(RequestHandler, "handle", handle)

        async def steps() -> None:
            slow = await connect(running)
            await send(slow, {"op": "lines"})
            quick = await connect(running)
            assert (await ask(quick, {"op": "detector"}))[0]["status"] == "ok"
            release.set()
            assert (await receive(slow))[0]["status"] == "ok"

        try:
            run(steps())
        finally:
            release.set()

    def test_a_client_that_leaves_during_a_request_leaves_no_error(
        self,
        running: server.BackgroundServer,
        monkeypatch: pytest.MonkeyPatch,
        caplog: pytest.LogCaptureFixture,
    ) -> None:
        release = threading.Event()
        started = threading.Event()
        answered = RequestHandler.handle

        def handle(self: RequestHandler, header: Any, buffers: Any = ()) -> Any:
            if header["op"] == "lines":
                started.set()
                assert release.wait(_TIMEOUT)
            return answered(self, header, buffers)

        monkeypatch.setattr(RequestHandler, "handle", handle)

        async def steps() -> None:
            gone = await connect(running)
            await send(gone, {"op": "lines"})
            assert await asyncio.to_thread(started.wait, _TIMEOUT)
            gone.close()
            release.set()
            other = await connect(running)
            await ask(other, {"op": "detector"})

        run(steps())
        running.stop()
        assert [r for r in caplog.records if r.levelno >= logging.ERROR] == []

    def test_a_large_image_fits(self, running: server.BackgroundServer) -> None:
        async def steps() -> None:
            connection = await connect(running)
            # past tornado's own limits of 10 and 100 MiB; the operation takes
            # no buffer, so the answer shows that it arrived whole
            large = bytes(101 * 1024 * 1024)
            header, _ = await ask(connection, {"op": "lines"}, (large,))
            assert header["error"] == "lines takes a list of 0 buffers"

        run(steps())


class TestFaultyFrames:
    @pytest.mark.parametrize(
        "text",
        [
            "not JSON",
            "[" * 100_000,
            "[]",
            "{}",
            '{"header": {"op": "detector"}}',
            '{"header": {"op": "detector"}, "buffers": -1}',
            '{"header": {"op": "detector"}, "buffers": 1.5}',
            '{"header": {"op": "detector"}, "buffers": true}',
            '{"header": {"op": "detector"}, "buffers": 9}',
            '{"header": {"op": "detector"}, "buffers": 1000000000000}',
            '{"header": {"op": "detector"}, "buffers": 0, "more": 1}',
            '{"header": "' + "a" * (2 * 1024 * 1024) + '", "buffers": 0}',
        ],
    )
    def test_a_faulty_text_message_closes_the_connection(
        self,
        running: server.BackgroundServer,
        caplog: pytest.LogCaptureFixture,
        text: str,
    ) -> None:
        async def steps() -> None:
            connection = await connect(running)
            await connection.write_message(text)
            assert await closed_with(connection) == 1002
            other = await connect(running)
            assert (await ask(other, {"op": "detector"}))[0]["status"] == "ok"

        run(steps())
        assert [r for r in caplog.records if r.levelno >= logging.ERROR] == []

    def test_a_buffer_that_was_not_announced_closes_the_connection(
        self, running: server.BackgroundServer
    ) -> None:
        async def steps() -> None:
            connection = await connect(running)
            await connection.write_message(b"bytes", binary=True)
            assert await closed_with(connection) == 1002

        run(steps())

    def test_a_text_where_a_buffer_is_due_closes_the_connection(
        self, running: server.BackgroundServer
    ) -> None:
        async def steps() -> None:
            connection = await connect(running)
            await connection.write_message(
                '{"header": {"op": "load_image"}, "buffers": 1}'
            )
            await connection.write_message("text")
            assert await closed_with(connection) == 1002

        run(steps())

    @pytest.mark.parametrize("header", [None, [], "detect", {"op": "nothing"}])
    def test_a_faulty_header_in_a_sound_frame_is_answered(
        self, running: server.BackgroundServer, header: object
    ) -> None:
        async def steps() -> None:
            connection = await connect(running)
            answer, _ = await ask(connection, header)
            assert answer["status"] == "error"
            assert (await ask(connection, {"op": "detector"}))[0]["status"] == "ok"

        run(steps())

    @pytest.mark.parametrize("sizes", [(2000,), (600, 600)])
    def test_the_size_of_a_request_is_bounded(
        self, monkeypatch: pytest.MonkeyPatch, sizes: tuple[int, ...]
    ) -> None:
        monkeypatch.setattr(server, "_MAX_REQUEST", 1024)

        async def steps(running: server.BackgroundServer) -> None:
            connection = await connect(running)
            await send(connection, {"op": "lines"}, tuple(map(bytes, sizes)))
            assert await closed_with(connection) == 1009

        with server.BackgroundServer(port=0) as running:
            run(steps(running))


class Opened(NamedTuple):
    """What the command asked a browser to open, as it was then."""

    address: str
    path: Path
    content: str
    mode: int
    directory_mode: int


class Installed(Tool):
    """A tool a package declares."""

    name = "Installed"

    def run(self, view: ToolView) -> Lines:
        return Lines(view.lines[:1])


class NamedLikeABuiltIn(Tool):
    """A package's tool under a name the session brings."""

    name = "Flip normals"

    def run(self, view: ToolView) -> None:
        """Do nothing."""


def declaring(
    monkeypatch: pytest.MonkeyPatch,
    group: str = "lsfm_analyzer.tools",
    **values: str,
) -> None:
    """Declare entry points, as installed packages do.

    :param monkeypatch: Restores the real ones afterwards.
    :param group: The group of the entry points.
    :param values: The object of each entry point by its name.
    """
    found = [EntryPoint(name, value, group) for name, value in values.items()]

    def entry_points(*, group: str) -> list[EntryPoint]:
        return [entry for entry in found if entry.group == group]

    monkeypatch.setattr(server, "entry_points", entry_points)
    monkeypatch.setattr(installed, "entry_points", entry_points)


class TestInstalledTools:
    def test_every_session_has_the_declared_tools(
        self, monkeypatch: pytest.MonkeyPatch, running: server.BackgroundServer
    ) -> None:
        declaring(monkeypatch, one=f"{__name__}:Installed")

        async def steps() -> None:
            for _ in range(2):
                connection = await connect(running)
                header, _ = await ask(connection, {"op": "tools"})
                assert [tool["name"] for tool in header["tools"]][-1] == "Installed"
                await ask(connection, {"op": "load_image"}, (png_bytes(),))
                await ask(connection, {"op": "detect"})
                header, _ = await ask(
                    connection, {"op": "run_tool", "name": "Installed"}
                )
                assert (header["status"], header["lines"]) == ("ok", 1)
                connection.close()

        run(steps())

    def test_a_tool_that_cannot_be_added_is_logged_and_skipped(
        self,
        monkeypatch: pytest.MonkeyPatch,
        caplog: pytest.LogCaptureFixture,
        running: server.BackgroundServer,
    ) -> None:
        declaring(
            monkeypatch,
            missing="no_such_module_of_tools:Tool",
            absent=f"{__name__}:Absent",
            no_tool=f"{__name__}:png_bytes",
            good=f"{__name__}:Installed",
        )

        async def steps() -> None:
            connection = await connect(running)
            header, _ = await ask(connection, {"op": "tools"})
            assert [tool["name"] for tool in header["tools"]] == [
                "Flip normals",
                "Flip direction",
                "Optimize position",
                "Join broken lines",
                "Filter by significance",
                "Installed",
            ]
            connection.close()

        with caplog.at_level(logging.WARNING):
            run(steps())
        for name in ("missing", "absent", "no_tool"):
            assert f"cannot add the tool {name!r}" in caplog.text
        assert "cannot add the tool 'good'" not in caplog.text
        assert running.token not in caplog.text


class TestInstalledNames:
    def test_a_tool_named_like_a_built_in_one_is_logged(
        self, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
    ) -> None:
        declaring(monkeypatch, taken=f"{__name__}:NamedLikeABuiltIn")
        with caplog.at_level(logging.WARNING):
            installed.add_installed_tools(Session())
        assert "cannot add the tool 'taken'" in caplog.text


class TestInstalledDetectors:
    GROUP = "lsfm_analyzer.detectors"

    def test_every_session_has_the_declared_detectors(
        self, monkeypatch: pytest.MonkeyPatch, running: server.BackgroundServer
    ) -> None:
        declaring(
            monkeypatch,
            self.GROUP,
            **{"Second one": "le_lsd:LsdCC_f64", "First": "le_lsd:LsdBurns_f64"},
        )

        async def steps() -> None:
            for _ in range(2):
                connection = await connect(running)
                header, _ = await ask(connection, {"op": "detector"})
                # by name, whatever order the packages are found in
                added = header["detectors"][len(DETECTORS) :]
                assert added == ["First", "Second one"]
                await ask(connection, {"op": "load_image"}, (png_bytes(),))
                header, _ = await ask(
                    connection, {"op": "set_detector", "detector": "Second one"}
                )
                assert header["status"] == "ok"
                header, _ = await ask(connection, {"op": "detect"})
                assert header["status"] == "ok" and header["lines"] > 0
                connection.close()

        run(steps())

    def test_a_detector_that_cannot_be_added_is_logged_and_skipped(
        self,
        monkeypatch: pytest.MonkeyPatch,
        caplog: pytest.LogCaptureFixture,
        running: server.BackgroundServer,
    ) -> None:
        declaring(
            monkeypatch,
            self.GROUP,
            missing="no_such_module_of_detectors:Detector",
            absent=f"{__name__}:Absent",
            no_detector=f"{__name__}:png_bytes",
            LsdCC="le_lsd:LsdBurns_f64",
            good="le_lsd:LsdCC_f64",
        )

        async def steps() -> None:
            connection = await connect(running)
            header, _ = await ask(connection, {"op": "detector"})
            assert header["detectors"] == [*DETECTORS, "good"]
            connection.close()

        with caplog.at_level(logging.WARNING):
            run(steps())
        for name in ("missing", "absent", "no_detector", "LsdCC"):
            assert f"cannot add the detector {name!r}" in caplog.text
        assert "cannot add the detector 'good'" not in caplog.text
        assert running.token not in caplog.text

    @pytest.mark.parametrize("reverse", [False, True])
    def test_a_name_declared_twice_is_taken_once_and_logged(
        self,
        monkeypatch: pytest.MonkeyPatch,
        caplog: pytest.LogCaptureFixture,
        reverse: bool,
    ) -> None:
        found = [
            EntryPoint("Mine", value, self.GROUP)
            for value in ("le_lsd:LsdBurns_f64", "le_lsd:LsdCC_f64")
        ]
        if reverse:
            found.reverse()
        monkeypatch.setattr(server, "entry_points", lambda *, group: found)
        session = Session()
        with caplog.at_level(logging.WARNING):
            server._add_installed_detectors(session)
        session.set_detector("Mine")
        # the first by its object, whatever order the packages are found in
        burns = Session()
        burns.set_detector("LsdBurns")
        assert [p.name for p in session.parameters()] == [
            p.name for p in burns.parameters()
        ]
        assert "cannot add the detector 'Mine'" in caplog.text


def looked_at() -> Session:
    """A script's session with lines."""
    session = Session()
    session.load_image(png_bytes())
    session.detect()
    return session


class TestSharedSession:
    """A server that is handed a session is a live view of it."""

    @pytest.fixture
    def session(self) -> Session:
        return looked_at()

    @pytest.fixture
    def serving(self, session: Session) -> Iterator[server.BackgroundServer]:
        with server.BackgroundServer(port=0, session=session) as background:
            yield background

    def test_every_connection_works_on_the_session(
        self, session: Session, serving: server.BackgroundServer
    ) -> None:
        async def steps() -> None:
            first = await connect(serving)
            second = await connect(serving)
            await ask(second, {"op": "lines"})  # both are open
            header, _ = await ask(
                first, {"op": "move_line", "line": 0, "shift": 2.0, "id": 1}
            )
            assert (header["id"], header["status"]) == (1, "ok")
            # the other connection is told, and reads the moved line
            notice, buffers = await receive(second)
            assert notice == {
                "changed": session.revision,
                "edited": True,
                "arrays": [],
            }
            assert buffers == []
            _, (lines,) = await ask(second, {"op": "lines", "id": 2})
            assert session.steps == ["Move line 0"]
            moved = session.lines
            assert moved is not None and lines == moved.tobytes()
            # the one that asked is not told: its next message is an answer
            header, _ = await ask(first, {"op": "steps", "id": 3})
            assert header["id"] == 3

        run(steps())

    def test_the_asking_tab_hears_what_a_listener_changes(
        self, session: Session, serving: server.BackgroundServer
    ) -> None:
        def react(change: Change) -> None:
            if not change.from_listener:
                session.move_line(1, shift=1.0)

        session.subscribe(react)

        async def steps() -> None:
            connection = await connect(serving)
            await send(
                connection, {"op": "move_line", "line": 0, "shift": 2.0, "id": 1}
            )
            first, _ = await receive(connection)
            assert first == {
                "changed": session.revision,
                "edited": True,
                "arrays": [],
            }
            answer, _ = await receive(connection)
            assert answer["id"] == 1

        run(steps())

    def test_a_change_of_the_script_is_told_to_all(
        self, session: Session, serving: server.BackgroundServer
    ) -> None:
        async def steps() -> None:
            connections = [await connect(serving), await connect(serving)]
            for connection in connections:
                await ask(connection, {"op": "lines"})
            await asyncio.to_thread(session.set_preprocessing, blur=1.0)
            for connection in connections:
                notice, _ = await receive(connection)
                assert notice == {
                    "changed": session.revision,
                    "edited": False,
                    "arrays": [],
                }

        run(steps())

    def test_a_notice_gets_between_no_header_and_its_buffers(
        self, session: Session, serving: server.BackgroundServer
    ) -> None:
        async def steps() -> None:
            connection = await connect(serving)
            await ask(connection, {"op": "lines"})
            done = threading.Event()

            def change() -> None:
                shift = 0.25
                while not done.is_set():
                    session.move_line(0, shift=shift)
                    shift = -shift
                    done.wait(0.001)

            changing = asyncio.create_task(asyncio.to_thread(change))
            try:
                for number in range(30):
                    await send(connection, {"op": "image", "id": number})
                    while True:  # ``receive`` fails on a text among buffers
                        header, _ = await receive(connection)
                        if "id" in header:
                            break
                    assert header["id"] == number
            finally:
                done.set()
                await changing

        run(steps())

    def test_nothing_is_shared_without_a_session(
        self, running: server.BackgroundServer
    ) -> None:
        async def steps() -> None:
            first = await connect(running)
            second = await connect(running)
            await ask(second, {"op": "lines"})
            await ask(first, {"op": "load_image"}, (png_bytes(),))
            header, _ = await ask(second, {"op": "lines", "id": 1})
            assert (header["id"], header["lines"]) == (1, None)

        run(steps())

    def test_installed_tools_are_added_under_free_names_alone(
        self, monkeypatch: pytest.MonkeyPatch, session: Session
    ) -> None:
        class Mine(Installed):
            """The script's own."""

        session.add_tool(Mine)
        declaring(monkeypatch, one=f"{__name__}:Installed")
        with server.BackgroundServer(port=0, session=session):
            pass
        (info,) = [info for info in session.tools() if info.name == "Installed"]
        assert info.description == "The script's own."

    def test_a_stopped_server_listens_no_more_to_the_session(
        self, session: Session
    ) -> None:
        with server.BackgroundServer(port=0, session=session):
            assert session._listeners
        assert session._listeners == []


class TestPair:
    """The page of two pictures and what its connections work on."""

    def test_its_page_is_served(
        self, running: server.BackgroundServer, static_dir: Path
    ) -> None:
        static_dir.mkdir()
        (static_dir / "pair.html").write_bytes(b"<p>pair</p>")

        status, fields, body = get(running, "/pair")

        assert (status, body) == (200, b"<p>pair</p>")
        assert fields["content-type"].startswith("text/html")

    def test_every_connection_has_a_pair_of_its_own(
        self, running: server.BackgroundServer
    ) -> None:
        async def steps() -> None:
            first = await connect(running)
            second = await connect(running)
            load = {"op": "load_image", "side": "left"}
            await ask(first, load, (png_bytes(),))
            header, _ = await ask(first, {"op": "detect", "side": "left"})
            assert header["lines"] > 0
            header, _ = await ask(first, {"op": "lines", "side": "right"})
            assert header["lines"] is None
            # the requests without a side are about a picture of their own
            header, _ = await ask(first, {"op": "lines", "id": 1})
            assert (header["id"], header["lines"]) == (1, None)
            header, _ = await ask(second, {"op": "lines", "side": "left"})
            assert header["lines"] is None
            header, _ = await ask(second, {"op": "matches", "id": 2})
            assert (header["id"], header["matches"]) == (2, None)

        run(steps())

    def test_a_served_pair_is_shared_and_its_changes_are_told(self) -> None:
        pair = Pair("LsdCC")
        for side in (pair.left, pair.right):
            side.load_image(png_bytes())
        pair.detect()

        async def steps(serving: server.BackgroundServer) -> None:
            first = await connect(serving)
            second = await connect(serving)
            await ask(second, {"op": "matches"})  # both are open

            await asyncio.to_thread(pair.right.move_line, 0, shift=1.0)
            for connection in (first, second):
                notice, _ = await receive(connection)
                assert notice == {
                    "changed": pair.right.revision,
                    "edited": True,
                    "side": "right",
                    "arrays": [],
                }

            header, _ = await ask(first, {"op": "match", "id": 1})
            assert (header["id"], header["status"]) == (1, "ok")
            # the one that asked has its answer, the other one the notice
            notice, _ = await receive(second)
            assert notice["pair"] is True and "side" not in notice
            header, _ = await ask(second, {"op": "matches", "id": 2})
            assert header["matcher"] == "lbd"

            await asyncio.to_thread(pair.set_matches, [[0, 0]])
            for connection in (first, second):
                notice, _ = await receive(connection)
                assert notice["pair"] is True

        def listeners() -> list[int]:
            sides = (pair.left, pair.right)
            return [len(side._listeners) for side in sides] + [len(pair._listeners)]

        before = listeners()
        with server.BackgroundServer(port=0, pair=pair) as serving:
            assert serving.page_url == f"{serving.url}pair#token={serving.token}"
            run(steps(serving))
        assert listeners() == before

    def test_a_server_takes_a_session_or_a_pair(self) -> None:
        with pytest.raises(ValueError, match="not both"):
            server.BackgroundServer(port=0, session=Session(), pair=Pair())


class TestShow:
    def test_a_script_waits_until_ctrl_c_and_goes_on(
        self, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
    ) -> None:
        session = looked_at()
        ports: list[int] = []

        def interrupted(background: server.BackgroundServer) -> None:
            ports.append(background.port)

            async def steps() -> None:
                connection = await connect(background)
                await ask(connection, {"op": "move_line", "line": 0, "shift": 2.0})

            run(steps())
            raise KeyboardInterrupt

        monkeypatch.setattr(server.BackgroundServer, "wait", interrupted)
        server.show(session, port=0, open_browser=False)

        assert session.steps == ["Move line 0"]
        assert f":{ports[0]}/#token=" in capsys.readouterr().out
        with pytest.raises(OSError):  # the server is closed
            socket.create_connection(("127.0.0.1", ports[0]), timeout=5).close()


class TestCommand:
    @pytest.fixture
    def opened(self, monkeypatch: pytest.MonkeyPatch) -> list[Opened]:
        """Stop the command as Ctrl+C does; collect what it opens."""

        def interrupted(_: server.BackgroundServer) -> None:
            raise KeyboardInterrupt

        opened: list[Opened] = []

        def browse(address: str) -> bool:
            path = Path(url2pathname(urlsplit(address).path))
            opened.append(
                Opened(
                    address,
                    path,
                    path.read_text() if path.is_file() else "",
                    path.stat().st_mode & 0o777 if path.is_file() else 0,
                    path.parent.stat().st_mode & 0o777 if path.is_file() else 0,
                )
            )
            return True

        monkeypatch.setattr(server.BackgroundServer, "wait", interrupted)
        monkeypatch.setattr("webbrowser.open", browse)
        return opened

    def test_the_page_url_is_printed_and_opened_through_a_private_file(
        self, opened: list[Opened], capsys: pytest.CaptureFixture[str]
    ) -> None:
        server.main(["--port", "0"])
        url = capsys.readouterr().out.strip()
        assert url.startswith("http://127.0.0.1:")
        token = url.partition("/#token=")[2]
        assert token
        [page] = opened
        # a command line is there for every user of the machine to read
        assert token not in page.address
        assert page.address.startswith("file://")
        assert (page.mode, page.directory_mode) == (0o600, 0o700)
        assert f'content="0; url={url}"' in page.content
        assert not page.path.exists()
        assert not page.path.parent.exists()

    def test_an_interrupted_command_ends_after_the_request_that_runs(self) -> None:
        environment = {**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)}
        command = subprocess.Popen(
            [sys.executable, "-c", _INTERRUPTED],
            stdout=subprocess.PIPE,
            text=True,
            env=environment,
        )
        assert command.stdout is not None
        output = command.stdout

        async def steps() -> None:
            url = (await asyncio.to_thread(output.readline)).strip()
            address, _, token = url.partition("/#token=")
            socket_url = f"{address.replace('http', 'ws')}/ws?token={token}"
            connection = await websocket_connect(socket_url)
            await send(connection, {"op": "detector"})
            assert await asyncio.to_thread(output.readline) == "running\n"
            command.send_signal(signal.SIGINT)
            rest = await asyncio.to_thread(output.read)
            assert rest.split() == ["handled", "ended"]

        try:
            run(steps())
            assert command.wait(_TIMEOUT) == 0
        finally:
            command.kill()
            command.wait()
            output.close()

    def test_no_browser_is_opened_on_request(
        self, opened: list[Opened], capsys: pytest.CaptureFixture[str]
    ) -> None:
        server.main(["--port", "0", "--no-browser", "--allow-origin", _ALLOWED])
        assert "/#token=" in capsys.readouterr().out
        assert opened == []

    @pytest.mark.parametrize(
        "arguments",
        [
            ["--allow-origin", "*"],
            ["--allow-origin", "tools.example"],
            ["--allow-origin", "https://tools.example/page"],
            ["--allow-origin", "https://*"],
            ["--allow-origin", "https://*.example"],
            ["--allow-origin", "https://tools.example:"],
            ["--allow-origin", "http://[::1]:"],
            ["--port", "65536"],
            ["--port", "-1"],
            ["image.png"],
        ],
    )
    def test_a_faulty_argument_ends_the_command(
        self, opened: list[Opened], arguments: list[str]
    ) -> None:
        with pytest.raises(SystemExit) as end:
            server.main(["--port", "0", *arguments])
        assert end.value.code == 2

    def test_a_port_in_use_ends_the_command(
        self,
        opened: list[Opened],
        running: server.BackgroundServer,
        capsys: pytest.CaptureFixture[str],
    ) -> None:
        with pytest.raises(SystemExit) as end:
            server.main(["--port", str(running.port)])
        assert end.value.code == 2
        assert str(running.port) in capsys.readouterr().err
        assert opened == []


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
