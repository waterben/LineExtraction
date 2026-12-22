"""Tests of the ETH3D converter on a small made-up scene."""

from __future__ import annotations

import json
import shutil
from pathlib import Path

import numpy as np
import pytest

from tools.scripts import convert_eth3d as eth3d

#: A slightly distorted camera and the pinhole camera of its photos.
DISTORTED = eth3d.Camera(
    "THIN_PRISM_FISHEYE",
    120,
    80,
    (90.0, 91.0, 60.5, 39.0, 0.2, 0.1, 1e-3, -2e-3, -0.03, 0.05, 1e-3, 2e-3),
)
UNDISTORTED = eth3d.Camera("PINHOLE", 126, 86, (90.0, 91.0, 63.0, 42.5))

#: Two photos that look along z, the second one unit to the right.
POSES = {"a.JPG": "1 0 0 0 0 0 0", "b.JPG": "1 0 0 0 -1 0 0"}


def plane_depth(rays: np.ndarray) -> np.ndarray:
    """Give the depth of a slanted plane along rays ``(x, y, 1)``."""
    ret: np.ndarray = 10 / (1 + 0.3 * rays[..., 0] - 0.2 * rays[..., 1])
    return ret


def distorted_depth() -> np.ndarray:
    """Give the plane's depth at every pixel of the distorted camera."""
    y, x = np.mgrid[0:80, 0:120] + 0.5
    pixels = np.stack([x, y], axis=-1)
    fx, fy, cx, cy = DISTORTED.params[:4]
    start: np.ndarray = (pixels - [cx, cy]) / [fx, fy]
    rays = start
    for _ in range(50):
        off = (pixels - eth3d.distort(rays, DISTORTED)) / [fx, fy]
        rays = rays + off
    assert np.abs(off).max() < 1e-9
    assert np.abs(rays - start).max() > 0.01, "the camera must distort"
    return plane_depth(rays)


def write_scene(root: Path, shift: str = "") -> Path:
    """Write a scene as the archives of ETH3D unpack it."""
    scene = root / "made_up"
    points = np.random.default_rng(1).uniform([-2, -2, 9], [3, 2, 11], (40, 3))
    for kind, camera in (("jpg", DISTORTED), ("undistorted", UNDISTORTED)):
        folder = scene / f"dslr_calibration_{kind}"
        folder.mkdir(parents=True)
        params = " ".join(str(p) for p in camera.params)
        (folder / "cameras.txt").write_text(
            f"# comment\n3 {camera.model} {camera.width} {camera.height} {params}\n"
        )
        lines = ["# comment"]
        for number, (name, pose) in enumerate(POSES.items()):
            seen = range(40) if name == "a.JPG" else range(5, 40)
            pose = shift or pose if kind == "jpg" else pose
            lines += [
                f"{number} {pose} 3 dslr_images_{kind}/{name}",
                "1.5 2.5 -1 " + " ".join(f"0 0 {k}" for k in seen),
            ]
        (folder / "images.txt").write_text("\n".join(lines) + "\n")
        (folder / "points3D.txt").write_text(
            "# comment\n"
            + "".join(
                f"{k} {x} {y} {z} 0 0 0 1 0 0\n" for k, (x, y, z) in enumerate(points)
            )
        )
    raw = scene / "ground_truth_depth" / "dslr_images"
    raw.mkdir(parents=True)
    depth = distorted_depth().astype("<f4")
    depth[:, :30] = np.inf
    depth.tofile(raw / "a.JPG")
    depth.tofile(raw / "b.JPG")
    return scene


def test_reads_poses_that_take_points_into_the_camera() -> None:
    half = np.sqrt(0.5)
    turn = eth3d.rotation_matrix([2 * half, 0, 0, 2 * half])
    np.testing.assert_allclose(turn @ [1, 0, 0], [0, 1, 0], atol=1e-12)


def test_distortion_without_terms_is_the_equidistant_fisheye() -> None:
    camera = eth3d.Camera("THIN_PRISM_FISHEYE", 9, 9, (2.0, 2.0, 4.0, 5.0) + (0.0,) * 8)
    pixels = eth3d.distort(np.array([[0.0, 0.0], [1.0, 0.0], [0.0, -1.0]]), camera)
    angle = np.pi / 4
    expected = np.array([[4, 5], [4 + 2 * angle, 5], [4, 5 - 2 * angle]])
    np.testing.assert_allclose(np.asarray(pixels), expected)


def test_distortion_takes_every_term_from_its_place() -> None:
    # a ray at the angle 0.5 in the direction (0.6, 0.8), so u = 0.3 and v = 0.4
    ray = np.tan(0.5) * np.array([0.6, 0.8])
    names = ("k1", "k2", "p1", "p2", "k3", "k4", "sx", "sy")
    # what 0.1 of each term adds to u and v, worked out from the formulas
    added = {
        "k1": (0.1 * 0.3 / 4, 0.1 * 0.4 / 4),
        "k2": (0.1 * 0.3 / 16, 0.1 * 0.4 / 16),
        "p1": (0.1 * 0.24, 0.1 * 0.57),
        "p2": (0.1 * 0.43, 0.1 * 0.24),
        "k3": (0.1 * 0.3 / 64, 0.1 * 0.4 / 64),
        "k4": (0.1 * 0.3 / 256, 0.1 * 0.4 / 256),
        "sx": (0.1 * 0.25, 0.0),
        "sy": (0.0, 0.1 * 0.25),
    }
    for place, name in enumerate(names):
        terms = [0.0] * 8
        terms[place] = 0.1
        camera = eth3d.Camera("THIN_PRISM_FISHEYE", 9, 9, (1.0, 1.0, 0.0, 0.0, *terms))
        expected = np.array([0.3, 0.4]) + added[name]
        np.testing.assert_allclose(eth3d.distort(ray, camera), expected, err_msg=name)


def test_angle_of_a_pair_uses_the_turned_camera() -> None:
    # both photos are three units from the origin, seen from -z and from +x
    ids = np.arange(eth3d.MIN_SHARED_POINTS)
    turned = eth3d.rotation_matrix([1, 0, 1, 0])
    center = np.array([3.0, 0.0, 0.0])
    photos = [
        eth3d.Photo("a", 0, np.eye(3), np.array([0.0, 0.0, 3.0]), ids),
        eth3d.Photo("b", 0, turned, -turned @ center, ids),
    ]
    points = {int(k): np.zeros(3) for k in ids}
    (pair,) = eth3d.find_pairs(photos, points)
    assert pair["angle"] == pytest.approx(90)


def test_depth_moves_to_the_undistorted_photo() -> None:
    resampler = eth3d.DepthResampler(DISTORTED, UNDISTORTED, 2)
    depth = resampler(distorted_depth())
    assert depth.shape == (43, 63)
    y, x = np.mgrid[0:43, 0:63] * 2 + 1.0
    fx, fy, cx, cy = UNDISTORTED.params
    truth = plane_depth(np.stack([(x - cx) / fx, (y - cy) / fy], axis=-1))
    known = np.isfinite(depth)
    assert known.mean() > 0.9
    # a value may come from a pixel beside the center; the depth changes by up to 0.5 % a pixel
    np.testing.assert_allclose(depth[known], truth[known], rtol=0.01)
    assert abs(np.mean(depth[known] / truth[known] - 1)) < 1e-3


def test_block_takes_its_measured_pixel_nearest_to_the_center() -> None:
    # hardly distorted near its center, and one pixel to the unit
    flat = eth3d.Camera("THIN_PRISM_FISHEYE", 8, 8, (1e4, 1e4, 4.0, 4.0) + (0.0,) * 8)
    pinhole = eth3d.Camera("PINHOLE", 8, 8, (1e4, 1e4, 4.0, 4.0))
    raw = np.full((8, 8), np.inf)
    raw[0, 0], raw[1, 2] = 7, 5
    raw[5, 5] = 0  # not a depth
    depth = eth3d.DepthResampler(flat, pinhole, 4)(raw)
    np.testing.assert_array_equal(depth, [[5, np.nan], [np.nan, np.nan]])


def test_refuses_depth_of_another_size() -> None:
    resampler = eth3d.DepthResampler(DISTORTED, UNDISTORTED, 4)
    with pytest.raises(ValueError, match="values"):
        resampler(np.ones(100))


def test_converts_a_scene(tmp_path: Path) -> None:
    scene = write_scene(tmp_path)
    assert eth3d.main([str(scene), "--depth"]) == 0
    result = json.loads((scene / "cameras.json").read_text())
    assert [frame["image"] for frame in result["frames"]] == [
        "dslr_images_undistorted/a.JPG",
        "dslr_images_undistorted/b.JPG",
    ]
    first, second = result["frames"]
    assert first["K"] == [[90.0, 0.0, 63.0], [0.0, 91.0, 42.5], [0.0, 0.0, 1.0]]
    assert second["t"] == [-1.0, 0.0, 0.0]
    assert first["depth"] == "depth/a.npy"
    assert second["depth"] == "depth/b.npy"
    depth = np.load(scene / first["depth"])
    assert depth.shape == (21, 31)
    assert np.isnan(depth[:, 0]).all()
    assert np.isfinite(depth[5:15, 15:25]).all()

    (pair,) = result["pairs"]
    assert pair["photos"] == [0, 1]
    assert (pair["shared"], pair["share"]) == (35, 1.0)
    # one unit apart, about ten away
    assert 4 < pair["angle"] < 7


def test_works_without_depth(tmp_path: Path) -> None:
    scene = write_scene(tmp_path)
    assert eth3d.main([str(scene)]) == 0
    frames = json.loads((scene / "cameras.json").read_text())["frames"]
    assert not any("depth" in frame for frame in frames)


def test_keeps_the_depth_of_an_earlier_run(tmp_path: Path) -> None:
    scene = write_scene(tmp_path)
    first = eth3d.convert_scene(scene, with_depth=True)
    shutil.rmtree(scene / "ground_truth_depth")
    assert eth3d.convert_scene(scene, with_depth=False) == first


def test_refuses_a_scene_with_a_depth_map_missing(tmp_path: Path) -> None:
    scene = write_scene(tmp_path)
    (scene / "ground_truth_depth" / "dslr_images" / "b.JPG").unlink()
    with pytest.raises(FileNotFoundError, match=r"b\.JPG"):
        eth3d.convert_scene(scene, with_depth=True)


def test_refuses_calibrations_that_disagree(tmp_path: Path) -> None:
    scene = write_scene(tmp_path, shift="1 0 0 0 0.5 0 0")
    with pytest.raises(ValueError, match="pose"):
        eth3d.convert_scene(scene, with_depth=True)


def test_refuses_an_unknown_camera_model(tmp_path: Path) -> None:
    path = tmp_path / "cameras.txt"
    path.write_text("0 OPENCV 10 10 1 1 5 5 0 0 0 0\n")
    with pytest.raises(ValueError, match="OPENCV"):
        eth3d.read_cameras(path)
