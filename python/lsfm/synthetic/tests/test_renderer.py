"""Tests for wireframe and textured rendering."""

import numpy as np

import le_geometry

from lsfm.synthetic.camera_rig import CameraRig, make_stereo_camera
from lsfm.synthetic.ground_truth import SceneGroundTruth, render_depth_map
from lsfm.synthetic.primitives import Box3D
from lsfm.synthetic.renderer import (
    render_all_textured_views,
    render_all_views,
    render_textured,
    render_wireframe,
)
from lsfm.synthetic.scene import Scene


def _make_test_gt() -> tuple[Scene, SceneGroundTruth]:
    """Create a simple GT for rendering tests."""
    scene = Scene()
    box = Box3D(width=2.0, height=2.0, depth=2.0)
    scene.add(box, le_geometry.Pose_f64())
    rig = CameraRig.orbital(
        n_cameras=4,
        target=(0.0, 0.0, 0.0),
        radius=10.0,
        height=2.0,
        focal_length=500.0,
        image_width=320,
        image_height=240,
    )
    gt = SceneGroundTruth(scene, rig)
    return scene, gt


class TestRenderWireframe:
    """Tests for wireframe rendering."""

    def test_output_shape(self) -> None:
        _, gt = _make_test_gt()
        img = render_wireframe(gt, 0)
        assert img.shape == (240, 320)
        assert img.dtype == np.uint8

    def test_background_color(self) -> None:
        _, gt = _make_test_gt()
        img = render_wireframe(gt, 0, background=128)
        # Most pixels should be background
        bg_count = np.sum(img == 128)
        assert bg_count > img.size * 0.5

    def test_has_drawn_lines(self) -> None:
        _, gt = _make_test_gt()
        img = render_wireframe(gt, 0, background=255, line_color=0)
        # Should have some dark pixels (lines)
        dark_pixels = np.sum(img < 128)
        assert dark_pixels > 0


class TestRenderAllViews:
    """Tests for render_all_views."""

    def test_returns_correct_count(self) -> None:
        _, gt = _make_test_gt()
        images = render_all_views(gt)
        assert len(images) == 4

    def test_all_images_correct_shape(self) -> None:
        _, gt = _make_test_gt()
        images = render_all_views(gt)
        for img in images:
            assert img.shape == (240, 320)


class TestRenderTextured:
    """Tests for textured rendering (returns RGB)."""

    def test_output_shape(self) -> None:
        scene, gt = _make_test_gt()
        img = render_textured(scene, gt, 0)
        assert img.shape == (240, 320, 3)
        assert img.dtype == np.uint8

    def test_has_texture_variation(self) -> None:
        scene, gt = _make_test_gt()
        img = render_textured(scene, gt, 0)
        # Textured image should have meaningful color variation
        assert img.std() > 5.0

    def test_has_edges(self) -> None:
        scene, gt = _make_test_gt()
        img = render_textured(scene, gt, 0)
        # Edge lines should produce dark pixels (default line_color=(10,10,10))
        gray = img.mean(axis=2)
        dark_pixels = np.sum(gray < 50)
        assert dark_pixels > 0


class TestRenderAllTexturedViews:
    """Tests for render_all_textured_views."""

    def test_returns_correct_count(self) -> None:
        scene, gt = _make_test_gt()
        images = render_all_textured_views(scene, gt)
        assert len(images) == 4

    def test_all_images_correct_shape(self) -> None:
        scene, gt = _make_test_gt()
        images = render_all_textured_views(scene, gt)
        for img in images:
            assert img.shape == (240, 320, 3)
            assert img.dtype == np.uint8


if __name__ == "__main__":
    import sys

    import pytest

    # Propagate pytest's exit status: py_test runs this file as a script and
    # passes only when the script exits 0.
    sys.exit(pytest.main([__file__, "-v", "-p", "no:cacheprovider"]))


class TestTexturesLieOnTheSurfaces:
    """The views of a rig see the same pattern at the same place."""

    def test_a_stereo_pair_agrees_at_every_depth(self) -> None:
        scene = Scene()
        scene.add(Box3D(width=6.0, height=2.0, depth=6.0), le_geometry.Pose_f64())
        cam = CameraRig.orbital(
            n_cameras=8,
            target=(0.0, 0.0, 0.0),
            radius=12.0,
            height=3.0,
            focal_length=800.0,
            image_width=640,
            image_height=480,
        ).cameras[1]
        baseline = 0.8
        rig = CameraRig([cam, make_stereo_camera(cam, baseline)])
        gt = SceneGroundTruth(scene, rig)
        left, right = (
            render_textured(scene, gt, view, draw_edges=False, show_ground=False)
            for view in (0, 1)
        )
        depths = [render_depth_map(scene, c, 640, 480) for c in rig.cameras]
        rows, cols = np.nonzero(np.isfinite(depths[0]))
        depth = depths[0][rows, cols]
        assert depth.max() > 1.5 * depth.min()

        # where the right view sees the same point, between two of its pixels
        shifted = cols - 800.0 * baseline / depth
        first = np.floor(shifted).astype(int)
        part = shifted - first
        both = (first >= 0) & (
            np.abs(depths[1][rows, first] - depth)
            + abs(depths[1][rows, first + 1] - depth)
            < 0.1
        )
        assert both.mean() > 0.8
        left_gray, right_gray = (i.mean(axis=2) for i in (left, right))
        seen = right_gray[rows, first] * (1 - part) + right_gray[rows, first + 1] * part
        pattern = left_gray[rows, cols]
        assert pattern[both].std() > 3
        assert np.abs(seen - pattern)[both].mean() < 1
