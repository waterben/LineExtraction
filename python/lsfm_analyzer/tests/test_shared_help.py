"""The help texts the web and the Qt Line Analyzer share, in ``resources/help``.

Both draw a part of Markdown with their own code, so a shared text keeps to what
the two draw alike.
"""

import re
import sys
from collections.abc import Callable
from pathlib import Path

import pytest

_ROOT = Path(__file__).parents[3]
_SHARED = _ROOT / "resources" / "help"
_WEB = _ROOT / "python" / "lsfm_analyzer" / "web"
_QT = _ROOT / "apps" / "line_analyzer"

_INCLUDE = re.compile(r"^<!-- help:include (\S+) -->$", re.MULTILINE)


def _included(pages: list[Path]) -> set[Path]:
    """Give the files the pages include, each as its path names it."""
    return {
        (page.parent / path).resolve()
        for page in pages
        for path in _INCLUDE.findall(page.read_text(encoding="utf-8"))
    }


def _web_pages() -> list[Path]:
    return sorted((_WEB / "guides").glob("*.md"))


def _qt_pages() -> list[Path]:
    return [_QT / "README.md", *sorted(_QT.glob("extensions/*/README.md"))]


def _texts() -> list[Path]:
    return sorted(_SHARED.glob("*.md"))


def _prose(text: str) -> str:
    """Give a text without its fenced blocks and code spans."""
    return re.sub(r"`[^`\n]*`", "", re.sub(r"(?ms)^```.*?^```$", "", text))


class TestSharedHelp:
    @pytest.mark.parametrize("pages", [_web_pages, _qt_pages], ids=["web", "qt"])
    def test_an_app_includes_every_shared_text_and_nothing_else(
        self, pages: Callable[[], list[Path]]
    ) -> None:
        assert _included(pages()) == {text.resolve() for text in _texts()}

    def test_the_web_page_holds_every_shared_text(self) -> None:
        source = (_WEB / "guides.ts").read_text(encoding="utf-8")

        for text in _texts():
            assert f'["{text.name}", ' in source

    @pytest.mark.parametrize("text", _texts(), ids=lambda path: path.stem)
    def test_both_apps_draw_it_alike(self, text: Path) -> None:
        source = text.read_text(encoding="utf-8")
        prose = _prose(source)

        # no titles, links, comments, or marks only one of the two reads
        assert not re.search(r"(?m)^#(?!# )", prose)
        assert not re.search(r"\]\(|<|>|(?<!\*)\*(?!\*)|&", prose)
        # the Qt window ends a list at a line that continues an item
        assert not re.search(r"(?m)^(?:- |\d+\. ).*\n +\S", prose)


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
