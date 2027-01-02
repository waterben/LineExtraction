"""The findings of tools/release/wheel_check.py on made-up wheels and reports."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import pytest

from tools.release import wheel_check

ENVIRONMENT = Path("/env")
FILES = ["le_gpu.so", "lsfm/__init__.py", "lsfm-1.0.dist-info/METADATA"]
METADATA = """\
Metadata-Version: 2.1
Name: lsfm
Version: 2026.1.5.1+cu126
Requires-Dist: numpy>=1.24.0
Requires-Dist: nvidia-cuda-runtime-cu12>=12.6
Requires-Dist: nvidia-cufft-cu12>=11.3
Requires-Dist: nvidia-npp-cu12>=12.3.1
"""


def report(**changes: Any) -> dict[str, Any]:
    sound = {
        "libraries": [
            "/usr/lib/libc.so.6",
            "/env/lib/python3.12/site-packages/nvidia/npp/lib/libnppc.so.12",
        ],
        "device": False,
        "auto_backend": "cpu",
        "device_backends": [],
        "device_matches_cpu": None,
    }
    return sound | changes


def test_a_sound_wheel_has_no_finding() -> None:
    assert wheel_check.wheel_findings(FILES, METADATA, "12.6") == []


def test_a_wheel_without_the_toolkit_suffix_is_a_finding() -> None:
    metadata = METADATA.replace("+cu126", "")
    assert wheel_check.wheel_findings(FILES, metadata, "12.6") == [
        "its version '2026.1.5.1' does not end in +cu126"
    ]


def test_a_wheel_of_another_toolkit_is_a_finding() -> None:
    assert wheel_check.wheel_findings(FILES, METADATA, "12.9") == [
        "its version '2026.1.5.1+cu126' does not end in +cu129"
    ]


def test_a_missing_nvidia_requirement_is_a_finding() -> None:
    metadata = METADATA.replace("nvidia-cufft-cu12", "nvidia-cufft-cu11")
    assert wheel_check.wheel_findings(FILES, metadata, "12.6") == [
        "it does not require nvidia-cufft-cu12"
    ]


@pytest.mark.parametrize(
    "name", ["libcudart.so.12", "libnppial.so.12.3.1.54", "libcusparse.so.12"]
)
def test_a_bundled_nvidia_library_is_a_finding(name: str) -> None:
    files = [*FILES, f"lsfm.libs/{name}"]
    assert wheel_check.wheel_findings(files, METADATA, "12.6") == [
        f"contains lsfm.libs/{name}"
    ]


@pytest.mark.parametrize(
    "name", ["libcuda.so", "libcuda.so.1", "libcuda-1a2b3c4d.so.1"]
)
def test_a_bundled_driver_library_is_a_finding(name: str) -> None:
    files = [*FILES, f"lsfm.libs/{name}"]
    assert wheel_check.wheel_findings(files, METADATA, "12.6") == [
        f"contains lsfm.libs/{name}"
    ]


def test_a_sound_run_without_a_device_has_no_finding() -> None:
    assert wheel_check.run_findings(report(), ENVIRONMENT, require_device=False) == []


def test_a_library_from_a_toolkit_is_a_finding() -> None:
    path = "/usr/local/cuda-12.6/lib64/libcufft.so.11"
    changed = report(libraries=[path, "/usr/lib/libcuda.so.1"])
    assert wheel_check.run_findings(changed, ENVIRONMENT, require_device=False) == [
        f"loads {path}, from outside the environment"
    ]


def test_a_library_no_requirement_provides_is_a_finding() -> None:
    needed = {
        "le_gpu.so": ["libcudart.so.12", "libstdc++.so.6", "ld-linux-x86-64.so.2"],
        "le_lfd.so": ["libm.so.6", "libarpack.so.2", "libc.so.6"],
    }
    assert wheel_check.needed_findings(needed) == [
        "le_lfd.so needs libarpack.so.2, which nothing the wheel asks for provides"
    ]


def test_a_wheel_that_loads_no_nvidia_library_is_a_finding() -> None:
    changed = report(libraries=["/usr/lib/libc.so.6"])
    assert wheel_check.run_findings(changed, ENVIRONMENT, require_device=False) == [
        "loads no NVIDIA library, so it is no CUDA build"
    ]


def test_a_missing_device_is_a_finding_only_where_one_is_required() -> None:
    assert wheel_check.run_findings(report(), ENVIRONMENT, require_device=True) == [
        "no CUDA device is usable, and one is required"
    ]


def test_leaving_the_cpu_without_a_device_is_a_finding() -> None:
    changed = report(auto_backend="cuda")
    assert wheel_check.run_findings(changed, ENVIRONMENT, require_device=False) == [
        "the policy 'auto' leaves the CPU without a device"
    ]


@pytest.mark.parametrize(
    ("backends", "matches", "findings"),
    [
        (["cuda", "cuda"], True, []),
        (
            ["cuda", "cuda"],
            False,
            ["a result of the device differs from the CPU's"],
        ),
        (
            ["cuda", "cpu"],
            True,
            ["an operator ran on the CPU under the policy 'cuda'"],
        ),
    ],
)
def test_a_device_must_run_both_operators_and_match_the_cpu(
    backends: list[str], matches: bool, findings: list[str]
) -> None:
    changed = report(
        device=True,
        auto_backend="cuda",
        device_backends=backends,
        device_matches_cpu=matches,
    )
    found = wheel_check.run_findings(changed, ENVIRONMENT, require_device=True)
    assert found == findings


def test_the_cpu_wheel_must_have_no_trace_of_cuda() -> None:
    cpu = (
        "Name: lsfm\nVersion: 2026.1.5.1\n"
        "Requires-Dist: numpy>=1.24.0\nRequires-Dist: Pillow>=10.0.0\n"
    )
    assert wheel_check.wheel_findings(FILES, cpu, None) == []
    found = wheel_check.wheel_findings(FILES, METADATA, None)
    assert found[0] == "its version '2026.1.5.1+cu126' has a local part"
    assert "it requires nvidia-npp-cu12, which the CPU wheel does not need" in found
    library = "/env/nvidia/npp/lib/libnppc.so.12"
    assert wheel_check.run_findings(
        report(libraries=[library]), ENVIRONMENT, cuda=False, require_device=False
    ) == [f"loads {library}, though it is the CPU wheel"]
