"""The browser that the browser tests drive, chosen by ``LSFM_BROWSER``."""

from __future__ import annotations

import os
from collections.abc import Callable
from typing import Any

import pytest

#: chromium, firefox or webkit.
_NAME = os.environ.get("LSFM_BROWSER", "chromium")


@pytest.fixture(scope="session")
def browser_name() -> str:
    """The browser under test."""
    return _NAME


@pytest.fixture(scope="session")
def launch() -> Callable[[Any], Any]:
    """Start the browser under test with a Playwright driver."""

    def launched(driver: Any) -> Any:
        if _NAME == "firefox":
            # WebGL in software, where the machine has no GPU; a headless
            # Firefox needs a display for it, such as xvfb-run gives
            return driver.firefox.launch(
                firefox_user_prefs={"webgl.force-enabled": True}
            )
        if _NAME == "webkit":
            return driver.webkit.launch()
        return driver.chromium.launch(args=["--enable-unsafe-swiftshader"])

    return launched
