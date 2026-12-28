"""Tests of the generator of the synthetic examples."""

from __future__ import annotations

from pathlib import Path

import pytest

from tools.scripts import generate_example_gt as generator

RESOURCES = Path(__file__).parents[3] / "resources"


@pytest.mark.parametrize(
    "scene", [generator.EASY_SCENE, generator.CHALLENGE_SCENE], ids=["easy", "hard"]
)
def test_the_committed_ground_truth_is_the_scene_s(
    scene: generator.SceneConfig, tmp_path: Path
) -> None:
    """A change of a scene without its committed file fails here."""
    written = generator.write_committed_ground_truth(scene, tmp_path)

    assert (RESOURCES / written.name).read_bytes() == written.read_bytes(), (
        f"resources/{written.name} is not what the scene gives; "
        "run tools/scripts/generate_example_gt.py"
    )
    assert (RESOURCES / scene.committed_name).is_file()
