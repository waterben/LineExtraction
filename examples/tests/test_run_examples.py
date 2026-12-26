"""Run the example and thesis programs the way a first user does.

Each one starts without arguments or with an image of this repository, on a
machine without a display, and has to end by itself with exit status 0. Bazel
builds these programs in every run, which does not show an image that is not
there or a window that can not open.

Left out are the programs that run for minutes: the threshold example and the
evaluations of the orientation and the sub-pixel precision.
"""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path.cwd()
WINDMILL = str(ROOT / "resources" / "windmill.jpg")
CIRCLE = str(ROOT / "resources" / "circle.png")

NO_ARGUMENTS = [
    "examples/edge/edge_precision",
    "examples/edge/edge_test",
    "examples/edge/nfa_test",
    "examples/edge/nms_test",
    "examples/edge/nms_variant_test",
    "examples/edge/pattern_test",
    "examples/edge/zc_test",
    "examples/edge/zc_variant_test",
    "examples/geometry/test_geometry_gt",
    "examples/geometry/test_geometry_line",
    "examples/geometry/test_geometry_poly",
    "examples/geometry/test_geometry_stereo_pluecker",
    "examples/imgproc/test_imgproc_fft",
    "examples/imgproc/test_imgproc_grad_ops",
    "examples/imgproc/test_imgproc_noise",
    "examples/imgproc/test_imgproc_pyramid",
    "examples/imgproc/test_imgproc_steer",
    "examples/imgproc/test_imgproc_step_line",
    "examples/lsd/lsd",
    "examples/lsd/lsd_cc_test",
    "examples/lsd/lsd_edge",
    "examples/lsd/lsd_graph",
    "examples/lsd/lsd_nfa",
    "examples/other/test_other_houghlines",
    "examples/thesis/derivative",
    "examples/thesis/pyramid",
    "examples/thesis/thesis_edge_segment_examples",
    "examples/thesis/thesis_zc_examples",
    "evaluation/thesis/eval_even_parameter",
    "evaluation/thesis/eval_filter_results",
]

# The pair of a stereo example is one image twice: its own pair is a download.
STEREO = [
    "examples/lfd/test_lfd_cv3_linematching",
    "examples/lfd/test_lfd_dsc",
    "examples/lfd/test_lfd_generic",
    "examples/lfd/test_lfd_match",
    "examples/lfd/test_lfd_motion_match",
    "examples/lfd/test_lfd_pair",
    "examples/lfd/test_lfd_stereo_match",
]

# These take a folder of images, or one, instead of their whole dataset.
ONE_IMAGE = [
    "evaluation/thesis/eval_color_test_rcmg",
    "evaluation/thesis/eval_color_test_sobel",
    "evaluation/thesis/eval_gradient_noise",
    "evaluation/thesis/eval_gradient_profiling",
]

WRITES_VISUALS = [
    "examples/thesis/thesis_edge_segment_examples",
    "examples/thesis/thesis_zc_examples",
]

# What to pass, and what the program then says, where its input is missing.
MISSING_INPUT = [
    ("examples/lfd/test_lfd_dsc", ["none.png", "none.png"], "setup_mdb_dataset.sh"),
    ("examples/lfd/test_lfd_video_match", [], "usage:"),
    ("examples/lfd/test_lfd_video_cv_matching", [], "usage:"),
    ("examples/lsd/lsd_video", ["none.avi"], "Can not read a frame of none.avi"),
    ("evaluation/thesis/eval_phase_dc", ["none"], "Found 0 images in none"),
]


def run(
    program: str, arguments: list[str], directory: Path
) -> subprocess.CompletedProcess[str]:
    """Run a program from ``directory``, as ``bazel run`` does, without a display."""
    environment = {
        name: value
        for name, value in os.environ.items()
        if name not in ("DISPLAY", "WAYLAND_DISPLAY")
    }
    environment["BUILD_WORKING_DIRECTORY"] = str(directory)
    return subprocess.run(
        [str(ROOT / program), *arguments],
        cwd=ROOT,
        env=environment,
        stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        check=False,
    )


@pytest.mark.parametrize(
    ("program", "arguments"),
    [(program, []) for program in NO_ARGUMENTS]
    + [(program, [WINDMILL, WINDMILL]) for program in STEREO]
    + [(program, [CIRCLE]) for program in ONE_IMAGE]
    + [(program, ["--write-visuals"]) for program in WRITES_VISUALS],
)
def test_runs_to_its_end(program: str, arguments: list[str], tmp_path: Path) -> None:
    """The program ends with status 0 and leaves no empty result."""
    result = run(program, arguments, tmp_path)
    assert result.returncode == 0, result.stdout[-4000:]
    assert "No window can open" not in result.stdout or any(
        tmp_path.glob("results/*/*.png")
    )
    for file in tmp_path.rglob("*.*"):
        assert file.stat().st_size > 0, f"{file} is empty"


@pytest.mark.parametrize(("program", "arguments", "message"), MISSING_INPUT)
def test_names_the_missing_input(
    program: str, arguments: list[str], message: str, tmp_path: Path
) -> None:
    """A program without its input says what it needs instead of aborting."""
    result = run(program, arguments, tmp_path)
    assert result.returncode == 1, result.stdout[-4000:]
    assert message in result.stdout


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v", "-p", "no:cacheprovider"]))
