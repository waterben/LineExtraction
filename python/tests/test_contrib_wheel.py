"""Tests of what the lsfm-contrib wheel declares to the Line Analyzer.

Bazel names the built wheels in ``LSFM_CONTRIB_WHEEL``, ``LSFM_WHEEL`` and
``LSFM_ANALYZER_WHEEL``; without them, as under a plain ``pytest``, they skip.
"""

from __future__ import annotations

import os
import subprocess
import sys
import zipfile
from importlib.metadata import distributions
from pathlib import Path

import pytest

if "LSFM_CONTRIB_WHEEL" not in os.environ:
    pytest.skip("bazel test builds the wheels", allow_module_level=True)

_GROUP = "lsfm_analyzer.detectors"

#: The detectors the wheel declares, each with the class it names.
_DETECTORS = {
    "LsdFGioi": "le_lsd_contrib:LsdFGioi_f64",
    "LsdEDLZ": "le_lsd_contrib:LsdEDLZ_f64",
    "LsdEL SUSAN": "le_lsd_susan:LsdELSusan_f64",
}

#: Loads the declared detectors as the web server does and runs each one, in a
#: process of its own, so that the modules come from the unpacked wheel.
_USE = """
import sys
from importlib.metadata import entry_points
from pathlib import Path

import numpy as np

from lsfm_analyzer import Session

wheel = Path(sys.argv[1])
image = np.full((128, 128), 40, dtype=np.uint8)
image[32:96, 32:96] = 210

session = Session()
session.load_image(image)
for entry in entry_points(group="lsfm_analyzer.detectors"):
    factory = entry.load()
    module = Path(sys.modules[factory.__module__].__file__)
    assert module.parent == wheel, f"{factory.__module__} is {module}"
    session.add_detector(entry.name, factory)
    session.set_detector(entry.name)
    assert session.presets, f"{entry.name} has no presets"
    assert len(session.detect()) >= 4, f"{entry.name} misses the square"
    for preset in session.presets:
        session.apply_preset(preset)
        session.detect()
    if session.has_profile:
        session.apply_profile()
        assert len(session.detect()) >= 4, f"{entry.name} with a profile"
    print(entry.name)
"""


@pytest.fixture(scope="module")
def unpacked(tmp_path_factory: pytest.TempPathFactory) -> Path:
    """Unpack the contrib wheel, as an installer does."""
    target = tmp_path_factory.mktemp("lsfm_contrib")
    with zipfile.ZipFile(os.environ["LSFM_CONTRIB_WHEEL"]) as wheel:
        wheel.extractall(target)
    return target.resolve()


def test_it_declares_the_three_detectors(unpacked: Path) -> None:
    (distribution,) = distributions(path=[str(unpacked)])
    declared = distribution.entry_points.select(group=_GROUP)
    assert {entry.name: entry.value for entry in declared} == _DETECTORS


def test_the_session_runs_each_declared_detector(unpacked: Path) -> None:
    environment = {
        **os.environ,
        "PYTHONPATH": os.pathsep.join([str(unpacked), *sys.path]),
    }
    run = subprocess.run(
        [sys.executable, "-c", _USE, str(unpacked)],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )
    assert run.returncode == 0, run.stderr
    assert set(run.stdout.splitlines()) == set(_DETECTORS)


@pytest.mark.parametrize("name", ["LSFM_WHEEL", "LSFM_ANALYZER_WHEEL"])
def test_the_mit_wheels_hold_none_of_them(name: str) -> None:
    modules = {value.split(":")[0] for value in _DETECTORS.values()}
    with zipfile.ZipFile(os.environ[name]) as wheel:
        held = {Path(path).name.split(".")[0] for path in wheel.namelist()}
        assert not held & modules
        for path in wheel.namelist():
            if path.endswith(".dist-info/entry_points.txt"):
                assert _GROUP not in wheel.read(path).decode()


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v", "-p", "no:cacheprovider"]))
