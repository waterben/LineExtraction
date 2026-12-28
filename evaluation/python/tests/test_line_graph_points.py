"""Tests of the point files of the line graph benchmark."""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from evaluation.python.tools import line_graph_benchmark as benchmark


def test_reads_the_points_of_a_pair(tmp_path: Path) -> None:
    """A pair has points where its file exists."""
    np.save(tmp_path / "pair.npy", np.arange(8.0).reshape(2, 4))

    points = benchmark.read_points(tmp_path, "pair")

    assert points is not None
    assert points.dtype == np.float32
    assert points.tolist() == [[0, 1, 2, 3], [4, 5, 6, 7]]
    assert benchmark.read_points(tmp_path, "other") is None
    assert benchmark.read_points(None, "pair") is None


def test_rejects_points_of_one_image_only(tmp_path: Path) -> None:
    """Every row needs a point in both photos."""
    np.save(tmp_path / "pair.npy", np.zeros((3, 2)))

    with pytest.raises(ValueError, match=r"\(N, 4\)"):
        benchmark.read_points(tmp_path, "pair")


def test_writes_both_photos_only_on_request(tmp_path: Path) -> None:
    """The photos are named after the pair."""
    photo = np.zeros((4, 6), np.uint8)

    benchmark.write_photos(None, "pair", photo, photo)
    assert list(tmp_path.iterdir()) == []
    benchmark.write_photos(tmp_path, "pair", photo, photo)

    assert sorted(path.name for path in tmp_path.iterdir()) == [
        "pair_a.png",
        "pair_b.png",
    ]


@pytest.mark.parametrize("ways", [(4, 4), (5, 4), (5, 5)])
def test_shows_points_where_every_pair_has_them(ways: tuple[int, int]) -> None:
    """The row with points never mixes pairs with and without points."""
    scores = [
        benchmark.Score(
            metrics=np.full((count, 3), 0.5),
            usable=(60, 60),
            possible=40,
            seconds=[0.01],
        )
        for count in ways
    ]

    table = benchmark.format_tables({"HPatches, by target image": {2: scores}})

    assert (benchmark.POINTS_METHOD in table) == (min(ways) == 5)


def test_scores_a_fifth_way_with_points() -> None:
    """Points add one way of matching to the score of a pair."""
    image = np.full((120, 160), 40, np.uint8)
    image[30:80, 30:90] = 200
    image[60:100, 110:140] = 120
    view = benchmark.describe(image)
    same = np.eye(len(view.usable), dtype=bool)
    ends = view.ends.astype(np.float32)
    points = np.tile((ends[:, :2] + ends[:, 2:]) / 2, 2)

    plain = benchmark.score_pair(view, view, same)
    pointed = benchmark.score_pair(view, view, same, points=points)

    assert plain is not None and pointed is not None
    assert plain.metrics.shape == (len(benchmark.METHODS), 3)
    assert pointed.metrics.shape == (len(benchmark.METHODS) + 1, 3)


def test_passes_each_photo_its_points(monkeypatch: pytest.MonkeyPatch) -> None:
    """The first two columns belong to the first photo."""
    import le_lfd  # type: ignore[import-untyped]

    seen: list[Any] = []

    class Recorder:
        def __init__(self, options: Any) -> None:
            pass

        def match(self, *arguments: Any) -> None:
            seen.extend(arguments[-2:])

    monkeypatch.setattr(le_lfd, "LineGraphMatcher", Recorder)
    view = benchmark.View([], None, np.empty(0), np.empty(0), np.empty(0), np.empty(0))
    points = np.arange(8, dtype=np.float32).reshape(2, 4)

    benchmark.match_graphs(view, view, 1.0, points)

    assert [array.tolist() for array in seen] == [[[0, 1], [4, 5]], [[2, 3], [6, 7]]]


def test_reads_a_path_from_where_the_user_is(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Under ``bazel run`` a relative path means the caller's folder."""
    monkeypatch.setenv("BUILD_WORKING_DIRECTORY", str(tmp_path))

    assert benchmark.user_path("points") == tmp_path / "points"
    assert benchmark.user_path("/elsewhere") == Path("/elsewhere")


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
