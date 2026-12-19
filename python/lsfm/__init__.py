"""lsfm — Python package for the LineExtraction project.

Provides shared utilities (dataset access, path resolution) and re-exports
the pybind11-based C++ extension modules (le_imgproc, le_edge, le_lsd, …).

Usage::

    # Import via namespace (preferred for new code)
    from lsfm import le_imgproc, le_edge, le_lsd

    # Import native modules directly (backward compatible)
    import le_imgproc

    # Utilities
    from lsfm.data import TestImages
"""

from __future__ import annotations

from importlib import metadata
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from types import ModuleType

    le_algorithm: ModuleType
    le_imgproc: ModuleType
    le_edge: ModuleType
    le_geometry: ModuleType
    le_gpu: ModuleType
    le_eval: ModuleType
    le_lfd: ModuleType
    le_lsd: ModuleType

# The installed wheel's version, which a release stamps; a checkout that
# imports the package from source reports 0.0.0.
try:
    __version__ = metadata.version("lsfm")
except metadata.PackageNotFoundError:
    __version__ = "0.0.0"

_NATIVE_MODULES = frozenset(
    {
        "le_algorithm",
        "le_imgproc",
        "le_edge",
        "le_geometry",
        "le_gpu",
        "le_eval",
        "le_lfd",
        "le_lsd",
    }
)

__all__ = [*sorted(_NATIVE_MODULES), "data"]


def __getattr__(name: str) -> object:
    """Lazily import native extension modules on first access.

    Allows ``from lsfm import le_imgproc`` without requiring the C++
    extensions to be loaded at package-import time.
    """
    if name in _NATIVE_MODULES:
        import importlib

        module = importlib.import_module(name)
        globals()[name] = module
        return module
    raise AttributeError(f"module 'lsfm' has no attribute {name!r}")
