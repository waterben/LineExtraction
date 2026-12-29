"""The web server of the Line Analyzer, for the person's own machine.

It serves the front end from ``static/`` and carries the requests of
:class:`~lsfm_analyzer.RequestHandler` over a WebSocket. Every connection has a
session of its own, and a :class:`~lsfm_analyzer.Pair` once it asks for two
pictures, unless the server is handed a session or a pair: then all of them work
on it and follow its changes, a live view of the script that holds it. A session
gets the tools and detectors that installed packages declare as entry points of
the groups ``lsfm_analyzer.tools`` and ``lsfm_analyzer.detectors``. It listens on
the loopback address only and lets a WebSocket in with its token alone. The token
is part of a request's address, so nothing here logs an address. The package's
README describes how requests travel.

Usage::

    python -m lsfm_analyzer.server

or from Python, in a thread of its own::

    from lsfm_analyzer.server import BackgroundServer

    with BackgroundServer(port=0) as server:
        print(server.page_url)

and to look at a script's session, until Ctrl+C::

    from lsfm_analyzer.server import show

    show(session)

Two pictures to match are at ``/pair``; a script hands its pair with
``show(pair=pair)``.
"""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import functools
import json
import logging
import os
import secrets
import socket
import tempfile
import threading
import webbrowser
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass, field
from importlib.metadata import entry_points
from pathlib import Path
from types import TracebackType
from typing import Any, Self
from urllib.parse import urlsplit

from tornado import netutil, web, websocket
from tornado.httpserver import HTTPServer

from lsfm_analyzer.installed import add_installed_tools
from lsfm_analyzer.pair import Pair, PairChange
from lsfm_analyzer.protocol import RequestHandler
from lsfm_analyzer.session import DETECTORS, Change, Session

_LOG = logging.getLogger(__name__)

_ADDRESS = "127.0.0.1"
_PORT = 8765
_STATIC = Path(__file__).with_name("static")

#: The entry points group by which an installed package declares detectors, each
#: under the name to choose it by.
_DETECTOR_GROUP = "lsfm_analyzer.detectors"

#: The names a request may call this machine by.
_LOOPBACK = ("127.0.0.1", "localhost", "[::1]")

#: The most bytes the buffers of one request have together.
_MAX_REQUEST = 128 * 1024 * 1024
#: The longest text message, which holds a request's header.
_MAX_HEADER = 1024 * 1024
#: The most buffers a request announces; no operation takes more than four.
_MAX_BUFFERS = 8
#: The longest body of an HTTP request: no address takes one.
_MAX_BODY = 64 * 1024


def _add_installed_detectors(session: Session) -> None:
    """Add the detectors that installed packages declare to a session.

    They are added in the order of their names, whatever order the packages
    are found in. One that cannot be loaded or added is logged and left out, as
    is a name that another package already declared. A name the session has
    stays as it is.

    :param session: The session.
    """
    found = entry_points(group=_DETECTOR_GROUP)
    added: set[str] = set()
    known = set(session.detectors) - set(DETECTORS)
    for entry in sorted(found, key=lambda e: (e.name, e.value)):
        if entry.name in known:
            continue  # a script's own detector stays
        try:
            if entry.name in added:
                raise ValueError(f"{entry.value}: the name is declared twice")
            session.add_detector(entry.name, entry.load())
            added.add(entry.name)
        except Exception:  # a package's own code, whatever it raises
            _LOG.warning("cannot add the detector %r", entry.name, exc_info=True)


def _fitted(session: Session) -> None:
    """Add the tools and detectors of installed packages to a session."""
    add_installed_tools(session)
    _add_installed_detectors(session)


def _new_pair() -> Pair:
    """Make the pair of a connection, its sides fitted like its session."""
    pair = Pair()
    _fitted(pair.left)
    _fitted(pair.right)
    return pair


def _authorities(port: int) -> frozenset[str]:
    """List the ``host:port`` texts that name this server."""
    named = {f"{name}:{port}" for name in _LOOPBACK}
    if port == 80:  # a browser leaves the default port out
        named.update(_LOOPBACK)
    return frozenset(named)


def _origin(text: str) -> str:
    """Write an allowed origin the way a browser sends it.

    :param text: ``http://host:port`` or ``https://host:port``.
    :return: The origin in lower case, without a default port.
    :raises ValueError: If the text is no such origin.
    """
    parts = urlsplit(text.lower().rstrip("/"))
    default = {"http": 80, "https": 443}.get(parts.scheme)
    if (
        default is None
        or not parts.hostname
        or "@" in parts.netloc
        or "*" in parts.netloc  # an origin is compared, not matched
        or parts.netloc.endswith(":")
        or parts.path
        or parts.query
        or parts.fragment
    ):
        raise ValueError(f"an origin is like https://host:port, not {text!r}")
    netloc = parts.netloc
    if parts.port == default:
        netloc = netloc.removesuffix(f":{default}")
    return f"{parts.scheme}://{netloc}"


@dataclass
class _Shared:
    """What the handlers of one server share.

    :param token: What a WebSocket has to state.
    :param hosts: The ``Host`` headers taken.
    :param origins: The origins taken, the server's own among them.
    :param session: The session of every connection, ``None`` for one each.
    :param pair: The pair of every connection, ``None`` for one each.
    :param sockets: The WebSockets that are open.
    :param busy: The requests that run.
    :param asking: Holds, in a thread that answers a request, the socket the
        request came from.
    """

    token: bytes
    hosts: frozenset[str]
    origins: frozenset[str]
    session: Session | None = None
    pair: Pair | None = None
    sockets: set[_Socket] = field(default_factory=set)
    busy: set[asyncio.Future[Any]] = field(default_factory=set)
    asking: threading.local = field(default_factory=threading.local)


def _log_status(handler: web.RequestHandler) -> None:
    """Log a refused request by its status alone, without its address."""
    if handler.get_status() >= 400:
        _LOG.warning("answered a request with %d", handler.get_status())


class _Guarded(web.RequestHandler):
    """Refuses a foreign ``Host`` and keeps a request's address out of the logs."""

    @property
    def shared(self) -> _Shared:
        shared: _Shared = self.settings["shared"]
        return shared

    def prepare(self) -> None:
        # a page that resolves its own name to this machine names itself here
        if self.request.headers.get("Host", "").lower() not in self.shared.hosts:
            raise web.HTTPError(403)

    def log_exception(
        self,
        typ: type[BaseException] | None,
        value: BaseException | None,
        tb: TracebackType | None,
    ) -> None:
        # tornado's own message holds the address, and the address the token
        if not isinstance(value, web.HTTPError):
            _LOG.error("a request failed", exc_info=value)


class _Missing(_Guarded):
    """Every address the server does not have."""

    def prepare(self) -> None:
        super().prepare()
        raise web.HTTPError(404)


class _File(_Guarded):
    """One file of the front end, which may not be there."""

    def initialize(self, path: Path, content_type: str, shared_across: bool) -> None:
        """Serve one file.

        :param path: The file.
        :param content_type: Its media type.
        :param shared_across: Whether pages of allowed origins may load it.
        """
        self._path = path
        self._content_type = content_type
        self._shared_across = shared_across

    def get(self) -> None:
        try:
            content = self._path.read_bytes()
        except FileNotFoundError:
            raise web.HTTPError(404) from None
        if self._shared_across:
            self.set_header("Vary", "Origin")
            origin = self.request.headers.get("Origin")
            if origin in self.shared.origins:
                self.set_header("Access-Control-Allow-Origin", origin)
        self.set_header("Content-Type", self._content_type)
        self.set_header("Cache-Control", "no-cache")
        self.write(content)


class _FrameError(Exception):
    """A message that does not fit the framing; the connection is closed.

    :param reason: What is wrong, short enough for a close frame.
    :param code: The WebSocket close code.
    """

    def __init__(self, reason: str, code: int = 1002) -> None:
        super().__init__(reason)
        self.reason = reason
        self.code = code


@dataclass
class _Request:
    """A request whose messages are arriving.

    :param header: The request's header, which the request handler checks.
    :param due: How many buffers were announced.
    :param buffers: Those that have arrived.
    """

    header: object
    due: int
    buffers: list[bytes] = field(default_factory=list)


def _announced(text: str) -> _Request:
    """Read the text message that opens a request.

    :param text: ``{"header": ..., "buffers": n}``.
    :return: The request, without its buffers.
    :raises _FrameError: If the text is something else.
    """
    if len(text) > _MAX_HEADER:
        raise _FrameError("the header is too long")
    try:
        frame = json.loads(text)
    except (ValueError, RecursionError) as error:
        raise _FrameError("the header is not JSON") from error
    if not isinstance(frame, dict) or set(frame) != {"header", "buffers"}:
        raise _FrameError("a text message holds header and buffers")
    due = frame["buffers"]
    if type(due) is not int or not 0 <= due <= _MAX_BUFFERS:
        raise _FrameError(f"buffers is a count from 0 to {_MAX_BUFFERS}")
    return _Request(frame["header"], due)


class _Socket(_Guarded, websocket.WebSocketHandler):
    """One connection, with a session of its own or the server's.

    Tornado reads the next message once :meth:`on_message` has returned, so the
    requests of a connection run one after another, in their order.
    """

    def prepare(self) -> None:
        super().prepare()
        given = self.request.query_arguments.get("token", [])
        if len(given) != 1 or not secrets.compare_digest(given[0], self.shared.token):
            raise web.HTTPError(403)
        # here too: tornado 6.6 does not ask check_origin about an origin whose
        # host matches, whatever its scheme
        origin = self.request.headers.get("Origin")
        if origin is not None and not self.check_origin(origin):
            raise web.HTTPError(403)

    def check_origin(self, origin: str) -> bool:
        # a client that states no origin, which no browser is, is not asked
        return origin.lower() in self.shared.origins

    def open(self, *args: str, **kwargs: str) -> None:
        self.set_nodelay(True)  # an answer is several small and large messages
        session = self.shared.session
        if session is None:
            session = Session()
            _fitted(session)
        # a handler of its own, so that no other connection's detection
        # supersedes one of this; the session's lock orders the requests
        self._requests = RequestHandler(session, self.shared.pair or _new_pair)
        self._request: _Request | None = None
        self._broken = False
        self.shared.sockets.add(self)

    def on_close(self) -> None:
        self.shared.sockets.discard(self)
        self._requests.close()

    async def on_message(self, message: str | bytes) -> None:
        if self._broken:
            return
        try:
            request = self._complete(message)
        except _FrameError as error:
            self._broken = True
            self.close(error.code, error.reason)
            return
        if request is None:
            return
        try:
            await self._answer(request)
        except websocket.WebSocketClosedError:
            _LOG.debug("a client left before its answer")
        except Exception:
            # tornado 6.5 would leave the client waiting for the answer
            _LOG.exception("a request failed")
            self._broken = True
            self.close(1011, "the server failed")

    def _complete(self, message: str | bytes) -> _Request | None:
        """Add a message to the request that is arriving.

        :param message: A text or a binary message.
        :return: The request, once all of it has arrived.
        :raises _FrameError: If the message does not fit here.
        """
        request = self._request
        if request is None:
            if isinstance(message, bytes):
                raise _FrameError("no header announced this buffer")
            request = _announced(message)
        elif isinstance(message, str):
            raise _FrameError("a buffer is due, not a text")
        else:
            request.buffers.append(message)
            if sum(map(len, request.buffers)) > _MAX_REQUEST:
                raise _FrameError("the request is too big", 1009)
        complete = len(request.buffers) == request.due
        self._request = None if complete else request
        return request if complete else None

    def _handle(self, request: _Request) -> tuple[dict[str, Any], list[memoryview]]:
        self.shared.asking.socket = self
        try:
            return self._requests.handle(request.header, request.buffers)
        finally:
            self.shared.asking.socket = None

    async def _answer(self, request: _Request) -> None:
        # in a thread, so that other connections are served meanwhile
        running = asyncio.get_running_loop().run_in_executor(
            None, self._handle, request
        )
        self.shared.busy.add(running)
        running.add_done_callback(self.shared.busy.discard)
        header, buffers = await running
        # without a pause in between, so that no notice of a change gets
        # between an answer's header and its buffers
        written = [self.write_message(json.dumps(header, allow_nan=False))]
        written += [self.write_message(bytes(b), binary=True) for b in buffers]
        await asyncio.gather(*written)

    def tell(self, notice: str) -> None:
        """Send a notice of a change, unless the client has left."""
        try:
            sent = self.write_message(notice)
        except websocket.WebSocketClosedError:
            return
        # a client that leaves before the notice is written is no fault
        sent.add_done_callback(lambda done: done.cancelled() or done.exception())


def _application(shared: _Shared, static_dir: Path) -> web.Application:
    """Build the tornado application.

    :param shared: What the handlers share.
    :param static_dir: Where the front end's files are, if they are there.
    :return: The application.
    """
    page = {
        "path": static_dir / "index.html",
        "content_type": "text/html; charset=utf-8",
        "shared_across": False,
    }
    pair_page = {**page, "path": static_dir / "pair.html"}
    script = {
        "path": static_dir / "viewer.js",
        "content_type": "text/javascript; charset=utf-8",
        "shared_across": True,
    }
    return web.Application(
        [
            (r"/", _File, page),
            (r"/pair", _File, pair_page),
            (r"/viewer\.js", _File, script),
            (r"/ws", _Socket),
        ],
        default_handler_class=_Missing,
        log_function=_log_status,
        websocket_max_message_size=_MAX_REQUEST,
        shared=shared,
    )


class BackgroundServer:
    """The server, running in a thread of its own.

    It listens once it is made. :meth:`stop` ends it, as does leaving its
    ``with`` block.

    :ivar port: The port it listens on.
    :ivar token: What a WebSocket has to state, as ``/ws?token=...``.
    :ivar url: The address of the page, without the token.
    :ivar page_url: The address that hands the page the token, in the fragment,
        which a browser does not send. With a pair, that of its page.

    Without a session or pair of its own to serve, every connection has its own.
    With one, the pages are a live view of it: they work on it, and each is told
    of what the others and the script change.
    """

    def __init__(
        self,
        port: int = _PORT,
        allowed_origins: Iterable[str] = (),
        *,
        static_dir: Path = _STATIC,
        session: Session | None = None,
        pair: Pair | None = None,
    ) -> None:
        """Listen on the loopback address and serve in a new thread.

        :param port: The port, 0 for a free one.
        :param allowed_origins: Origins of other pages that may connect, such
            as ``http://localhost:8000``.
        :param static_dir: Where ``index.html`` and ``viewer.js`` are.
        :param session: A session for every connection to work on and follow,
            ``None`` for one each. Whoever has the token works on it then. The
            installed tools and detectors are added under names it lacks.
        :param pair: A pair for every connection to work on and follow, as
            ``session``; the requests without a side act on its left picture.
        :raises ValueError: If an origin is no origin, the port no port, or
            both a session and a pair are given.
        :raises OSError: If the port cannot be listened on.
        """
        if not 0 <= port <= 65535:  # a larger one would wrap around
            raise ValueError("a port is a number from 0 to 65535")
        if session is not None and pair is not None:
            raise ValueError("serve a session or a pair, not both")
        allowed = [_origin(origin) for origin in allowed_origins]
        sockets = netutil.bind_sockets(port, _ADDRESS, socket.AF_INET)
        self.port: int = sockets[0].getsockname()[1]
        self.token = secrets.token_urlsafe(32)
        self.url = f"http://{_ADDRESS}:{self.port}/"
        page = "" if pair is None else "pair"
        self.page_url = f"{self.url}{page}#token={self.token}"
        hosts = _authorities(self.port)
        # nothing listens on [::1], so no page of this server comes from there
        own = {f"http://{host}" for host in hosts if not host.startswith("[")}
        shared = _Shared(
            self.token.encode(),
            hosts,
            frozenset(own.union(allowed)),
            session if pair is None else pair.left,
            pair,
        )
        self._loop = asyncio.new_event_loop()
        self._stopping = asyncio.Event()
        # waited on instead of the thread: Python 3.12 takes a thread whose
        # join Ctrl+C interrupts for one that has ended
        self._stopped = threading.Event()
        self._unsubscribe: list[Callable[[], None]] = []
        if session is not None:
            _fitted(session)
            self._unsubscribe.append(
                session.subscribe(functools.partial(self._changed, shared, {}))
            )
        if pair is not None:
            for side in ("left", "right"):
                one: Session = getattr(pair, side)
                _fitted(one)
                self._unsubscribe.append(
                    one.subscribe(
                        functools.partial(self._changed, shared, {"side": side})
                    )
                )
            self._unsubscribe.append(
                pair.subscribe(functools.partial(self._pair_changed, shared))
            )
        threading.Thread(
            target=self._run,
            args=(shared, static_dir, sockets),
            name="lsfm-analyzer-server",
            daemon=True,
        ).start()

    def _changed(self, shared: _Shared, of: dict[str, str], change: Change) -> None:
        """Tell the connections of a change, but the one whose request made it.

        Runs in the thread that changed the session. ``of`` names the side of a
        pair whose session it is.
        """
        # what a listener changes during a request is news to the asking tab too
        asking = getattr(shared.asking, "socket", None)
        if change.from_listener:
            asking = None
        notice = {"changed": change.revision, "edited": change.keeps_selection}
        self._tell(shared, {**notice, **of}, asking)

    def _pair_changed(self, shared: _Shared, change: PairChange) -> None:
        """Tell the connections of a change between the two pictures.

        A change of a picture alone is told of by its session.
        """
        if change.parts <= {"left", "right"}:
            return
        notice = {"changed": change.revision, "edited": True, "pair": True}
        self._tell(shared, notice, getattr(shared.asking, "socket", None))

    def _tell(
        self, shared: _Shared, fields: dict[str, Any], asking: _Socket | None
    ) -> None:
        notice = json.dumps({**fields, "arrays": []})

        def tell() -> None:
            for client in list(shared.sockets):
                if client is not asking:
                    client.tell(notice)

        with contextlib.suppress(RuntimeError):  # the loop is closed: stopped
            self._loop.call_soon_threadsafe(tell)

    def _run(
        self, shared: _Shared, static_dir: Path, sockets: list[socket.socket]
    ) -> None:
        try:
            with asyncio.Runner(loop_factory=lambda: self._loop) as runner:
                runner.run(self._serve(shared, static_dir, sockets))
        finally:
            self._stopped.set()

    async def _serve(
        self, shared: _Shared, static_dir: Path, sockets: list[socket.socket]
    ) -> None:
        server = HTTPServer(
            _application(shared, static_dir),
            max_body_size=_MAX_BODY,
            # holds a largest message and what follows it
            max_buffer_size=_MAX_REQUEST + _MAX_HEADER,
        )
        server.add_sockets(sockets)
        await self._stopping.wait()
        server.stop()
        for client in list(shared.sockets):
            connection = client.ws_connection
            client.close(1001, "the server stops")
            if connection is not None and connection.stream is not None:
                connection.stream.close()  # without waiting for the client
        await server.close_all_connections()
        if shared.busy:
            await asyncio.wait(list(shared.busy))

    def wait(self) -> None:
        """Block until the server is stopped."""
        self._stopped.wait()

    def stop(self) -> None:
        """Close every connection and the port; a request that runs ends first.

        Do not hold the served session's lock while you call it: a request that
        waits for the lock would never end.
        """
        for unsubscribe in self._unsubscribe:
            unsubscribe()
        with contextlib.suppress(RuntimeError):  # the loop is closed: stopped
            self._loop.call_soon_threadsafe(self._stopping.set)
        self._stopped.wait()

    def __enter__(self) -> Self:
        return self

    def __exit__(self, *_: object) -> None:
        self.stop()


def _redirect_file(directory: Path, url: str) -> str:
    """Write a page that leads a browser to an address with the token.

    A browser is started with what it opens on its command line, which every
    user of the machine can read. So it is given a file that only this user can
    read, not the address.

    :param directory: A directory of this user alone.
    :param url: Where the file leads.
    :return: The file's address.
    """
    path = directory / "open.html"
    descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
        stream.write(
            "<!doctype html>\n"
            '<meta charset="utf-8">\n'
            f'<meta http-equiv="refresh" content="0; url={url}">\n'
            "<title>Line Analyzer</title>\n"
            f'<a href="{url}">Open the Line Analyzer</a>\n'
        )
    return path.as_uri()


def _serve_until_interrupted(background: BackgroundServer, open_browser: bool) -> None:
    """Print a server's address, open its page and wait for Ctrl+C.

    :param background: The server, which is stopped at the end.
    :param open_browser: Whether to open the page in a browser.
    """
    # the directory is its user's alone, and goes with the file when this ends
    with background, tempfile.TemporaryDirectory(prefix="lsfm-analyzer-") as private:
        print(background.page_url, flush=True)
        with contextlib.suppress(KeyboardInterrupt):
            if open_browser:
                webbrowser.open(_redirect_file(Path(private), background.page_url))
            background.wait()


def show(
    session: Session | None = None,
    *,
    port: int = _PORT,
    allowed_origins: Iterable[str] = (),
    open_browser: bool = True,
    pair: Pair | None = None,
) -> None:
    """Show a session or a pair in the browser and wait until Ctrl+C.

    A script's way to look at what it has done and to work on it by hand: what
    is done on the page is in the session when this returns. In a notebook,
    interrupting the kernel ends it.

    :param session: The session to show, ``None`` for a new one for every tab.
    :param port: The port, 0 for a free one.
    :param allowed_origins: As for :class:`BackgroundServer`.
    :param open_browser: Whether to open the page, whose address is printed
        either way.
    :param pair: A pair to show on its page instead of a session.
    :raises ValueError: As :class:`BackgroundServer`.
    :raises OSError: As :class:`BackgroundServer`.
    """
    background = BackgroundServer(port, allowed_origins, session=session, pair=pair)
    _serve_until_interrupted(background, open_browser)


def main(argv: Sequence[str] | None = None) -> None:
    """Run the command ``lsfm-analyzer`` until it is interrupted.

    :param argv: The arguments, by default those of the process.
    """
    parser = argparse.ArgumentParser(
        prog="lsfm-analyzer",
        description="Serve the Line Analyzer to a browser on this machine.",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=_PORT,
        help=f"port on {_ADDRESS}, 0 for a free one (default: {_PORT})",
    )
    parser.add_argument(
        "--allow-origin",
        action="append",
        default=[],
        metavar="ORIGIN",
        help="let pages of this origin connect too; may be repeated",
    )
    parser.add_argument(
        "--no-browser", action="store_true", help="only print the page's address"
    )
    arguments = parser.parse_args(argv)
    logging.basicConfig(format="%(levelname)s %(name)s: %(message)s")
    try:
        background = BackgroundServer(arguments.port, arguments.allow_origin)
    except (OSError, ValueError) as error:
        parser.error(f"cannot serve on port {arguments.port}: {error}")
    _serve_until_interrupted(background, not arguments.no_browser)


if __name__ == "__main__":
    main()
