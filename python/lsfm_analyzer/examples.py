"""The example images the Line Analyzer offers to load.

They lie beside this module in an installed wheel, and in ``resources/`` of a
checkout. Two of them come with the ground truth of their lines. The wheel holds
only those two; the others are the repository's.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Example:
    """An example image.

    :param name: What it is loaded by.
    :param image: The image's file name.
    :param truth: The file name of its ground truth, ``None`` without one.
    """

    name: str
    image: str
    truth: str | None = None


EXAMPLES = (
    Example("easy", "synthetic_simple.png", "synthetic_simple_gt.csv"),
    Example("hard", "synthetic_challenge.png", "synthetic_challenge_gt.csv"),
    Example("windmill", "windmill.jpg"),
    Example("office", "office.png"),
    Example("circle", "circle.png"),
    Example("step line", "step_line.png"),
)


def _folder(name: str) -> Path | None:
    """Give the folder that holds a file of an example.

    :param name: The file's name.
    :return: The folder, or ``None`` where the file is not installed.
    """
    # an installed wheel holds copies inside the package; a checkout and Bazel
    # runfiles have the repository's, at the same place beside it
    here = Path(__file__)
    for folder in (here.with_name("examples"), here.parents[2] / "resources"):
        if (folder / name).is_file():
            return folder
    return None


def available() -> list[Example]:
    """List the examples whose files are installed."""
    return [
        example
        for example in EXAMPLES
        if _folder(example.image) is not None
        and (example.truth is None or _folder(example.truth) is not None)
    ]


def read(name: str) -> tuple[bytes, bytes | None]:
    """Read an example's image and ground truth.

    :param name: One of :func:`available`'s names; never a path.
    :return: The content of the image file and of the ground truth file.
    :raises KeyError: If there is no such example.
    """
    by_name = {example.name: example for example in available()}
    example = by_name[name]
    image = _content(example.image)
    return image, None if example.truth is None else _content(example.truth)


def _content(name: str) -> bytes:
    folder = _folder(name)
    assert folder is not None
    return (folder / name).read_bytes()
