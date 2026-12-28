"""Uploads that reach a notebook's kernel in several messages.

Jupyter takes 10 MiB in one message of a view, so a view sends a larger image
or file in parts. The first part holds the request's header and, under
``upload``, the sizes of its buffers; every part holds the next bytes of all of
them, one after the other::

    {"id": ..., "op": ..., "upload": {"part": 0, "parts": 3, "sizes": [n]}}
    {"id": ..., "upload": {"part": 1, "parts": 3}}
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

from lsfm_analyzer.session import AnalyzerError

#: The most bytes the buffers of one upload have together, as the web server's
#: limit for a request.
MAX_UPLOAD = 128 * 1024 * 1024
#: The most parts of one upload.
_MAX_PARTS = 128
#: The most uploads that wait for their parts; the oldest goes first.
_MAX_PENDING = 4


@dataclass
class _Upload:
    """An upload whose parts are arriving."""

    header: dict[str, Any]
    parts: int
    sizes: list[int]
    taken: int = 0
    data: bytearray = field(default_factory=bytearray)


def _count(value: object) -> bool:
    return type(value) is int and value >= 0


class Uploads:
    """Put the parts of the views' uploads together."""

    def __init__(self) -> None:
        self._pending: dict[str, _Upload] = {}

    def take(
        self, content: object, buffers: list[Any]
    ) -> tuple[object, list[Any]] | None:
        """Take one message of a view.

        :param content: The message: a request's header, or one part of one.
        :param buffers: The message's buffers.
        :return: The request and its buffers, the message itself where it is no
            part; ``None`` while parts are missing.
        :raises AnalyzerError: If a part does not fit its upload, which is
            dropped then.
        """
        if not isinstance(content, dict) or "upload" not in content:
            return content, buffers
        key, upload = content.get("id"), content["upload"]
        if not isinstance(key, str) or not isinstance(upload, dict):
            raise AnalyzerError("an upload's part has an id and says which it is")
        part, parts = upload.get("part"), upload.get("parts")
        if part == 0:
            self._start(key, content, upload)
        pending = self._pending.pop(key, None)
        if pending is None:
            raise AnalyzerError("an upload's parts arrived without its first one")
        if (part, parts) != (pending.taken, pending.parts) or len(buffers) != 1:
            raise AnalyzerError("an upload's parts arrived out of order")
        data = memoryview(buffers[0]).cast("B")
        if len(pending.data) + data.nbytes > sum(pending.sizes):
            raise AnalyzerError("an upload is larger than it announced")
        pending.data += data
        pending.taken += 1
        if pending.taken < pending.parts:
            self._pending[key] = pending
            return None
        if len(pending.data) != sum(pending.sizes):
            raise AnalyzerError("an upload is smaller than it announced")
        view, start, whole = memoryview(pending.data), 0, []
        for size in pending.sizes:
            whole.append(view[start : start + size])
            start += size
        return pending.header, whole

    def _start(
        self, key: str, content: dict[str, Any], upload: dict[str, Any]
    ) -> None:
        parts, sizes = upload.get("parts"), upload.get("sizes")
        if type(parts) is not int or not 0 < parts <= _MAX_PARTS:
            raise AnalyzerError(f"an upload has 1 to {_MAX_PARTS} parts")
        if not isinstance(sizes, list) or not all(map(_count, sizes)):
            raise AnalyzerError("an upload states the size of each buffer")
        if sum(sizes) > MAX_UPLOAD:
            raise AnalyzerError(
                f"a notebook takes an upload up to {MAX_UPLOAD >> 20} MiB; "
                "load a larger file in Python"
            )
        header = {name: value for name, value in content.items() if name != "upload"}
        self._pending.pop(key, None)
        while len(self._pending) >= _MAX_PENDING:
            del self._pending[next(iter(self._pending))]
        self._pending[key] = _Upload(header, parts, sizes)
