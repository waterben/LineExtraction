#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = [
#     "kornia==0.10.0",
#     "numpy==2.6.0",
#     "pillow==13.0.0",
#     "torch==2.16.0",
# ]
# ///
"""Describe segments by DISK descriptors from beside them.

For every ``<pair>_a.png`` and ``<pair>_b.png`` of a folder with its
``_segments.npy``, as ``line_graph_benchmark --write-photos`` writes them, this
writes one unit row per segment for ``line_graph_benchmark --descriptors``.

The dense DISK descriptors are sampled every :data:`STEP` pixels along a segment,
:data:`OFFSET` pixels to its left and to its right. Each side is averaged and
scaled to unit length, and both sides side by side make the row.

DISK and PyTorch are not dependencies of this repository. ``uv`` installs them
into an environment of their own, and the weights are downloaded on first use::

    uv run --script evaluation/python/tools/disk_descriptors.py /tmp/photos /tmp/disk
"""

from __future__ import annotations

import argparse
import importlib
import logging
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image

log = logging.getLogger("disk_descriptors")

#: PyTorch, imported by name: it is installed for this script only.
torch: Any = importlib.import_module("torch")

#: Distance of the sampled places from their segment, in pixels.
OFFSET = 5.0

#: Distance of the sampled places along their segment, in pixels.
STEP = 2.0


def sample(dense: Any, places: np.ndarray) -> np.ndarray:
    """Read dense descriptors at places between pixels.

    :param dense: Descriptors of an image, shape ``(C, H, W)``.
    :param places: x and y of the places, with the center of the top-left pixel
        at (0, 0), shape ``(N, 2)``.
    :return: Their descriptors by bilinear interpolation, shape ``(N, C)``.
    """
    size = torch.tensor([dense.shape[2], dense.shape[1]], dtype=torch.float32)
    grid = 2 * (torch.from_numpy(places.astype(np.float32)) + 0.5) / size - 1
    values = torch.nn.functional.grid_sample(
        dense[None], grid[None, None], padding_mode="border", align_corners=False
    )
    ret: np.ndarray = values[0, :, 0].T.numpy()
    return ret


def describe(dense: Any, segments: np.ndarray) -> np.ndarray:
    """Describe segments by the descriptors on both of their sides.

    :param dense: Descriptors of the image, shape ``(C, H, W)``.
    :param segments: x and y of start and end point, shape ``(N, 4)``.
    :return: One unit row per segment, shape ``(N, 2 C)``.
    """
    rows = np.zeros((len(segments), 2 * dense.shape[0]), np.float32)
    for row, (x1, y1, x2, y2) in zip(rows, segments):
        start, way = np.array([x1, y1]), np.array([x2 - x1, y2 - y1])
        length = max(float(np.linalg.norm(way)), 1e-6)
        along = np.linspace(0, 1, max(int(length / STEP), 1) + 1)
        places = start + along[:, None] * way
        normal = np.array([-way[1], way[0]]) / length
        sides = [
            sample(dense, places + sign * OFFSET * normal).mean(axis=0)
            for sign in (1, -1)
        ]
        row[:] = np.concatenate(
            [side / max(float(np.linalg.norm(side)), 1e-6) for side in sides]
        ) / np.sqrt(2)
    return rows


def main() -> None:
    """Describe the segments of all photos of a folder."""
    parser = argparse.ArgumentParser(
        description="Write the descriptor files of line_graph_benchmark."
    )
    parser.add_argument("photos", type=Path, help="Folder of photos and segments.")
    parser.add_argument("descriptors", type=Path, help="Folder to write into.")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    photos = sorted(args.photos.glob("*.png"))
    if not photos:
        parser.error(f"no photos in {args.photos}")
    args.descriptors.mkdir(parents=True, exist_ok=True)
    kornia: Any = importlib.import_module("kornia.feature")
    disk = kornia.DISK.from_pretrained("depth").eval()

    for index, path in enumerate(photos, 1):
        image = torch.from_numpy(np.array(Image.open(path).convert("RGB")))
        image = image.permute(2, 0, 1)[None].float() / 255
        height, width = image.shape[2:]
        # the network halves the photo four times
        padded = torch.nn.functional.pad(image, (0, -width % 16, 0, -height % 16))
        with torch.inference_mode():
            _, dense = disk.heatmap_and_dense_descriptors(padded)
            segments = np.load(
                path.with_name(f"{path.stem}_segments.npy"), allow_pickle=False
            )
            rows = describe(dense[0, :, :height, :width].cpu(), segments)
        np.save(args.descriptors / f"{path.stem}.npy", rows)
        log.info("%d/%d %s: %d segments", index, len(photos), path.stem, len(rows))


if __name__ == "__main__":
    main()
