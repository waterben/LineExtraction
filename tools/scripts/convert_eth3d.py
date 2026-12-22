#!/usr/bin/env python3
"""Convert the calibration and the depth of an ETH3D scene for our tools.

``setup_eth3d.sh`` runs this after unpacking a scene. It reads the text files
of the calibration and writes ``cameras.json``:

- ``frames``: for each undistorted photo its file, camera matrix ``K``, size
  and pose, where ``R @ X + t`` takes a point of the scene into the camera.
- ``pairs``: photos that see common points, with the number of points and the
  median angle in degrees between the two viewing rays.

ETH3D gives depth for the original photos only, which are distorted, as raw
numbers of 97 MB per photo. With ``--depth`` each map is resampled to the
undistorted photo, at one value per block of pixels, and stored as
``depth/<photo>.npy``. ``K`` and the depth both count from the corner of the
first pixel: block ``(row, column)`` covers the pixels from
``depth_reduction * column`` to ``depth_reduction * (column + 1)``, and a block
without a measurement holds NaN. Without ``--depth``, maps that are already
there stay listed.

Usage::

    python tools/scripts/convert_eth3d.py resources/datasets/ETH3D/pipes --depth
"""

from __future__ import annotations

import argparse
import itertools
import json
import sys
from collections.abc import Iterator, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

#: Side of the block of undistorted pixels that shares one depth value.
DEPTH_REDUCTION = 4

#: Fewest common points of two photos that make them a pair.
MIN_SHARED_POINTS = 30

Array = NDArray[np.floating[Any]]


@dataclass(frozen=True)
class Camera:
    """Intrinsics of one camera, as a line of ``cameras.txt`` gives them."""

    model: str
    width: int
    height: int
    params: tuple[float, ...]

    def matrix(self) -> Array:
        """Return the camera matrix, without any distortion."""
        fx, fy, cx, cy = self.params[:4]
        return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]])


@dataclass(frozen=True)
class Photo:
    """Pose and observations of one photo, as ``images.txt`` gives them."""

    name: str
    camera: int
    rotation: Array
    translation: Array
    #: Ids of the points of the scene that the photo shows, each once.
    points: NDArray[np.int64]


def _lines(path: Path) -> Iterator[str]:
    """Yield the lines of a calibration file without its comments."""
    with path.open(encoding="utf-8") as file:
        for line in file:
            if not line.startswith("#"):
                yield line.strip()


def read_cameras(path: Path) -> dict[int, Camera]:
    """Read ``cameras.txt``.

    :param path: Path of the file.
    :return: The cameras by id.
    :raises ValueError: If a camera has a model ETH3D does not use.
    """
    counts = {"PINHOLE": 4, "THIN_PRISM_FISHEYE": 12}
    ret = {}
    for line in filter(None, _lines(path)):
        number, model, width, height, *params = line.split()
        if counts.get(model) != len(params):
            raise ValueError(f"{path}: cannot read camera {number} of model {model}")
        ret[int(number)] = Camera(
            model, int(width), int(height), tuple(float(p) for p in params)
        )
    return ret


def rotation_matrix(quaternion: Sequence[float]) -> Array:
    """Turn a quaternion ``(w, x, y, z)`` of any length into a rotation."""
    w, x, y, z = np.asarray(quaternion, dtype=float) / np.linalg.norm(quaternion)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def read_photos(path: Path) -> list[Photo]:
    """Read ``images.txt``, whose photos take two lines each.

    :param path: Path of the file.
    :return: The photos, sorted by name.
    """
    # the second line, of the observations, is empty if there are none
    lines = list(_lines(path))
    ret = []
    for head, observations in zip(lines[0::2], lines[1::2], strict=True):
        fields = head.split(maxsplit=9)
        ids = np.array(observations.split()[2::3], dtype=np.int64)
        ret.append(
            Photo(
                name=fields[9],
                camera=int(fields[8]),
                rotation=rotation_matrix([float(f) for f in fields[1:5]]),
                translation=np.array([float(f) for f in fields[5:8]]),
                points=np.unique(ids[ids >= 0]),
            )
        )
    return sorted(ret, key=lambda photo: photo.name)


def read_points(path: Path) -> dict[int, Array]:
    """Read the positions of ``points3D.txt`` by the id of the point."""
    ret = {}
    for line in filter(None, _lines(path)):
        number, x, y, z, _ = line.split(maxsplit=4)
        ret[int(number)] = np.array([float(x), float(y), float(z)])
    return ret


def find_pairs(
    photos: Sequence[Photo], points: Mapping[int, Array]
) -> list[dict[str, Any]]:
    """Find the photos that see common points of the scene.

    :param photos: The photos.
    :param points: Positions of the points by id.
    :return: For each pair the two photos, as places in ``photos``, the number
        of common points, its share of the points of the photo that has fewer,
        and the median angle in degrees between the rays to them.
    """
    centers = [-photo.rotation.T @ photo.translation for photo in photos]
    ret = []
    for i, j in itertools.combinations(range(len(photos)), 2):
        shared = np.intersect1d(photos[i].points, photos[j].points, assume_unique=True)
        if len(shared) < MIN_SHARED_POINTS:
            continue
        positions = np.array([points[number] for number in shared.tolist()])
        rays = [positions - centers[k] for k in (i, j)]
        rays = [ray / np.linalg.norm(ray, axis=1)[:, None] for ray in rays]
        cosines = np.clip(np.sum(rays[0] * rays[1], axis=1), -1, 1)
        fewer = min(len(photos[i].points), len(photos[j].points))
        ret.append(
            {
                "photos": [i, j],
                "shared": len(shared),
                "share": round(len(shared) / fewer, 4),
                "angle": round(float(np.degrees(np.median(np.arccos(cosines)))), 3),
            }
        )
    return ret


def distort(points: Array, camera: Camera) -> Array:
    """Project points of the plane ``z = 1`` with the THIN_PRISM_FISHEYE model.

    The formulas are those of https://www.eth3d.net/documentation.

    :param points: Points, shape ``(..., 2)``.
    :param camera: A camera of that model.
    :return: Pixels, counted from the corner of the first one.
    """
    fx, fy, cx, cy, k1, k2, p1, p2, k3, k4, sx, sy = camera.params
    radius = np.linalg.norm(points, axis=-1)
    theta = np.arctan(radius)
    scale = np.divide(theta, radius, out=np.ones_like(radius), where=radius > 0)
    u, v = points[..., 0] * scale, points[..., 1] * scale
    square = theta**2
    radial = 1 + square * (k1 + square * (k2 + square * (k3 + square * k4)))
    x = u * radial + 2 * p1 * u * v + p2 * (square + 2 * u * u) + sx * square
    y = v * radial + 2 * p2 * u * v + p1 * (square + 2 * v * v) + sy * square
    return np.stack([fx * x + cx, fy * y + cy], axis=-1)


class DepthResampler:
    """Brings depth maps of a distorted camera to the undistorted photo."""

    def __init__(self, distorted: Camera, undistorted: Camera, reduction: int) -> None:
        """Prepare for all photos of one camera.

        :param distorted: The camera of the original photos and the depth.
        :param undistorted: The pinhole camera of the undistorted photos.
        :param reduction: Side of a block of undistorted pixels.
        """
        self._size = distorted.width * distorted.height
        rows, columns = np.mgrid[
            0 : undistorted.height // reduction, 0 : undistorted.width // reduction
        ]
        offsets = np.arange(reduction) + 0.5
        # the pixels of a block, those next to its center first
        block = sorted(
            itertools.product(offsets, offsets),
            key=lambda o: (o[0] - reduction / 2) ** 2 + (o[1] - reduction / 2) ** 2,
        )
        fx, fy, cx, cy = undistorted.params[:4]
        self._sources: list[NDArray[np.int64]] = []
        for dy, dx in block:
            plane = np.stack(
                [
                    (columns * reduction + dx - cx) / fx,
                    (rows * reduction + dy - cy) / fy,
                ],
                axis=-1,
            )
            pixels = np.floor(distort(plane, distorted)).astype(np.int64)
            x, y = pixels[..., 0], pixels[..., 1]
            inside = (x >= 0) & (x < distorted.width) & (y >= 0)
            inside &= y < distorted.height
            # one value past the end stands for "outside"
            self._sources.append(np.where(inside, y * distorted.width + x, self._size))

    def __call__(self, depth: Array) -> NDArray[np.float32]:
        """Resample one depth map.

        :param depth: Depth of the distorted photo, row by row, infinite where
            nothing was measured.
        :return: Depth of each block, from its measured pixel nearest to the
            center, or NaN.
        :raises ValueError: If the map does not have the size of the camera.
        """
        if depth.size != self._size:
            raise ValueError(f"depth has {depth.size} values, not {self._size}")
        values = np.append(depth.astype(np.float32, copy=False), np.float32(np.nan))
        values[~(np.isfinite(values) & (values > 0))] = np.nan
        ret: NDArray[np.float32] = values[self._sources[0]]
        for source in self._sources[1:]:
            empty = np.isnan(ret)
            ret[empty] = values[source[empty]]
        return ret


def depth_file(photo: Photo) -> str:
    """Return where a scene keeps the depth of a photo."""
    return f"depth/{Path(photo.name).stem}.npy"


def convert_depth(
    scene: Path, photos: Sequence[Photo], cameras: dict[int, Camera]
) -> None:
    """Resample the depth maps of a scene.

    :param scene: Directory of the scene.
    :param photos: The undistorted photos.
    :param cameras: Their cameras.
    :raises FileNotFoundError: If a photo has no depth map.
    :raises ValueError: If the two calibrations do not agree.
    """
    calibration = scene / "dslr_calibration_jpg"
    distorted = read_cameras(calibration / "cameras.txt")
    originals = {
        Path(photo.name).name: photo
        for photo in read_photos(calibration / "images.txt")
    }
    (scene / "depth").mkdir(exist_ok=True)
    resamplers: dict[tuple[int, int], DepthResampler] = {}
    for photo in photos:
        name = Path(photo.name).name
        original = originals[name]
        if not (
            np.allclose(original.rotation, photo.rotation, atol=1e-5)
            and np.allclose(original.translation, photo.translation, atol=1e-4)
        ):
            raise ValueError(f"{name}: the two calibrations differ in the pose")
        key = (original.camera, photo.camera)
        if key not in resamplers:
            # the index of a camera is large, and scenes have several cameras
            resamplers.clear()
            resamplers[key] = DepthResampler(
                distorted[key[0]], cameras[key[1]], DEPTH_REDUCTION
            )
        source = scene / "ground_truth_depth" / "dslr_images" / name
        depth = resamplers[key](np.fromfile(source, dtype="<f4"))
        np.save(scene / depth_file(photo), depth)


def convert_scene(scene: Path, with_depth: bool) -> dict[str, Any]:
    """Convert one scene and write its ``cameras.json``.

    :param scene: Directory of the scene.
    :param with_depth: Whether to resample its depth maps.
    :return: What was written.
    """
    calibration = scene / "dslr_calibration_undistorted"
    cameras = read_cameras(calibration / "cameras.txt")
    photos = read_photos(calibration / "images.txt")
    if with_depth:
        convert_depth(scene, photos, cameras)
    has_depth = all((scene / depth_file(photo)).is_file() for photo in photos)
    frames = []
    for photo in photos:
        camera = cameras[photo.camera]
        frame = {
            "image": photo.name,
            "R": photo.rotation.tolist(),
            "t": photo.translation.tolist(),
            "K": camera.matrix().tolist(),
            "width": camera.width,
            "height": camera.height,
        }
        if has_depth:
            frame["depth"] = depth_file(photo)
            frame["depth_reduction"] = DEPTH_REDUCTION
        frames.append(frame)
    ret = {
        "scene": scene.name,
        "n_images": len(frames),
        "frames": frames,
        "pairs": find_pairs(photos, read_points(calibration / "points3D.txt")),
    }
    with (scene / "cameras.json").open("w", encoding="utf-8") as file:
        json.dump(ret, file, indent=1)
    return ret


def main(argv: Sequence[str] | None = None) -> int:
    """Convert the scenes named on the command line."""
    parser = argparse.ArgumentParser(description="Convert unpacked ETH3D scenes.")
    parser.add_argument("scenes", nargs="+", type=Path, help="Scene directories.")
    parser.add_argument(
        "--depth", action="store_true", help="Resample the depth maps too."
    )
    args = parser.parse_args(argv)
    for scene in args.scenes:
        result = convert_scene(scene, args.depth)
        depths = sum("depth" in frame for frame in result["frames"])
        print(
            f"{result['scene']}: {result['n_images']} photos, {depths} with depth, "
            f"{len(result['pairs'])} pairs"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
