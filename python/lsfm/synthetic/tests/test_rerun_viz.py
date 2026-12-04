"""Tests for Rerun visualization helpers.

These tests verify that logging functions run without errors on
representative data.  They do NOT verify visual output.
"""

try:
    # Under Bazel the rerun-sdk wheel's .pth file is not processed; this
    # module from //tools/bazel/third_party:rerun_sdk adds it to sys.path.
    import rerun_pth_fix as _  # noqa: F401
except ImportError:
    pass

from lsfm.synthetic.rerun_viz import reconstruction_blueprint


class TestReconstructionBlueprint:
    """Tests for blueprint factory."""

    def test_creates_blueprint(self) -> None:
        bp = reconstruction_blueprint(4)
        assert bp is not None

    def test_single_view(self) -> None:
        bp = reconstruction_blueprint(1)
        assert bp is not None

    def test_many_views_capped(self) -> None:
        # Should not crash with > 4 views (caps at 4 panels)
        bp = reconstruction_blueprint(10)
        assert bp is not None


if __name__ == "__main__":
    import sys

    import pytest

    # Propagate pytest's exit status: py_test runs this file as a script and
    # passes only when the script exits 0.
    sys.exit(pytest.main([__file__, "-v", "-p", "no:cacheprovider"]))
