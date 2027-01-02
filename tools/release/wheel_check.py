"""Installs an `lsfm` wheel into an empty environment and reports what is wrong.

    python3 -m tools.release.wheel_check <wheel> --cuda 12.6 [--require-device]
    python3 -m tools.release.wheel_check <wheel>

First the file: the version of a CUDA wheel names the toolkit, it requires
NVIDIA's runtime packages and contains no NVIDIA library. Without `--cuda` the
wheel is the CPU one, which must have none of that. Then the installed wheel, run by
tools/release/wheel_smoke.py: every `le_*` module imports, every NVIDIA
library comes from the environment rather than from a toolkit on the machine,
no module needs another library than a documented one, and the gradient runs on the CPU. Where there is a CUDA device, the gradient
and a frequency filter run on it too and must match the CPU.
Without a device that last part is left out, unless `--require-device` asks
for one. Exits 1 with one line per finding. It needs `uv`, `readelf` and PyPI.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import tempfile
import zipfile
from collections.abc import Iterable, Mapping, Sequence
from email.parser import Parser
from pathlib import Path, PurePosixPath
from typing import Any

_ROOT = Path(__file__).resolve().parents[2]

# The libraries a CUDA build of the modules links, but not the driver's own,
# libcuda.so, which only the driver can provide.
_NVIDIA_LIBRARY = re.compile(
    r"^lib(cudart|cublas|cufft|cufile|cupti|curand|cusolver|cusparse|npp"
    r"|nvjitlink|nvjpeg|nvrtc|nvvm)[^/]*\.so",
    re.IGNORECASE,
)
_DRIVER_LIBRARY = re.compile(r"^libcuda(-[0-9a-f]+)?\.so")
# What the modules may need from the machine itself: the C and C++ runtimes.
_SYSTEM_LIBRARY = re.compile(
    r"^(ld-linux-.*|lib(c|m|mvec|dl|rt|pthread|stdc\+\+|gcc_s))\.so"
)
_NVIDIA_PACKAGES = (
    "nvidia-cuda-runtime",
    "nvidia-cufft",
    "nvidia-npp",
)


def is_nvidia_library(path: str) -> bool:
    return _NVIDIA_LIBRARY.match(PurePosixPath(path).name) is not None


def is_driver_library(path: str) -> bool:
    """The driver's own library, which a machine provides and a wheel must not,
    also under the name with a hash that a repair tool gives a bundled copy."""
    return _DRIVER_LIBRARY.match(PurePosixPath(path).name) is not None


def wheel_findings(files: Iterable[str], metadata: str, cuda: str | None) -> list[str]:
    """What the wheel's file list and METADATA say that a wheel built with
    the toolkit release `cuda`, such as 12.6, or without CUDA must not."""
    findings = [
        f"contains {name}"
        for name in files
        if is_nvidia_library(name) or is_driver_library(name)
    ]
    headers = Parser().parsestr(metadata)
    version = headers["Version"] or ""
    required = {
        re.split(r"[^A-Za-z0-9._-]", requirement, maxsplit=1)[0]
        for requirement in headers.get_all("Requires-Dist") or []
    }
    if cuda is None:
        if "+" in version:
            findings.append(f"its version {version!r} has a local part")
        return findings + [
            f"it requires {name}, which the CPU wheel does not need"
            for name in sorted(required - {"numpy", "Pillow"})
        ]
    suffix = "+cu" + cuda.replace(".", "")
    if not version.endswith(suffix):
        findings.append(f"its version {version!r} does not end in {suffix}")
    major = cuda.split(".")[0]
    findings += [
        f"it does not require {package}-cu{major}"
        for package in _NVIDIA_PACKAGES
        if f"{package}-cu{major}" not in required
    ]
    return findings


def needed_findings(needed: Mapping[str, Iterable[str]]) -> list[str]:
    """The libraries modules need that neither an NVIDIA package nor a machine
    set up as docs/BAZEL.md says provides. Run on a build machine, the wheel
    would find them there and pass."""
    return [
        f"{module} needs {library}, which nothing the wheel asks for provides"
        for module, libraries in sorted(needed.items())
        for library in libraries
        if not is_nvidia_library(library) and not _SYSTEM_LIBRARY.match(library)
    ]


def run_findings(
    report: Mapping[str, Any],
    environment: Path,
    *,
    cuda: bool = True,
    require_device: bool,
) -> list[str]:
    """What wheel_smoke.py's report on the installed wheel shows is wrong."""
    libraries = [path for path in report["libraries"] if is_nvidia_library(path)]
    if not cuda:
        return [f"loads {path}, though it is the CPU wheel" for path in libraries]
    findings = [
        f"loads {path}, from outside the environment"
        for path in libraries
        if not Path(path).is_relative_to(environment)
    ]
    if not libraries:
        findings.append("loads no NVIDIA library, so it is no CUDA build")
    if report["device"]:
        if set(report["device_backends"]) != {"cuda"}:
            findings.append("an operator ran on the CPU under the policy 'cuda'")
        elif not report["device_matches_cpu"]:
            findings.append("a result of the device differs from the CPU's")
    elif require_device:
        findings.append("no CUDA device is usable, and one is required")
    elif report["auto_backend"] != "cpu":
        findings.append("the policy 'auto' leaves the CPU without a device")
    return findings


def read_wheel(wheel: Path) -> tuple[list[str], str]:
    """The names in the wheel, and its METADATA."""
    with zipfile.ZipFile(wheel) as archive:
        names = archive.namelist()
        metadata = next(name for name in names if name.endswith(".dist-info/METADATA"))
        return names, archive.read(metadata).decode()


def install_and_run(wheel: Path, environment: Path) -> dict[str, Any]:
    """The smoke report of the wheel, installed into a new environment."""
    python = environment / "bin" / "python"
    version = (_ROOT / ".python-version").read_text().strip()
    # A toolkit on LD_LIBRARY_PATH would be searched before the environment.
    env = {key: value for key, value in os.environ.items() if key != "LD_LIBRARY_PATH"}
    for command in (
        ["uv", "venv", "--quiet", "--python", version, str(environment)],
        ["uv", "pip", "install", "--python", str(python), str(wheel)],
    ):
        subprocess.run(command, check=True, env=env)
    smoke = Path(__file__).with_name("wheel_smoke.py")
    result = subprocess.run(
        [str(python), "-I", str(smoke)],
        check=True,
        env=env,
        stdout=subprocess.PIPE,
        text=True,
    )
    report: dict[str, Any] = json.loads(result.stdout)
    return report


def needed_libraries(environment: Path) -> dict[str, list[str]]:
    """What each installed `le_*` module names as NEEDED."""
    needed = {}
    for module in environment.glob("lib/python*/site-packages/le_*.so"):
        result = subprocess.run(
            ["readelf", "--dynamic", "--wide", str(module)],
            check=True,
            stdout=subprocess.PIPE,
            text=True,
        )
        needed[module.name] = re.findall(r"\(NEEDED\).*\[(.+)\]", result.stdout)
    return needed


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    parser.add_argument("wheel", type=Path)
    parser.add_argument("--cuda", help="the toolkit release of a CUDA wheel, as 12.6")
    parser.add_argument("--require-device", action="store_true")
    args = parser.parse_args(argv)
    if args.require_device and args.cuda is None:
        parser.error("--require-device needs --cuda")

    findings = wheel_findings(*read_wheel(args.wheel), args.cuda)
    # A wheel that is wrong as a file would only fail to install or import.
    if not findings:
        with tempfile.TemporaryDirectory() as directory:
            environment = Path(directory).resolve() / "venv"
            try:
                report = install_and_run(args.wheel.resolve(), environment)
                needed = needed_libraries(environment)
            except subprocess.CalledProcessError as error:
                findings.append(f"{error.cmd[0]} exited {error.returncode}")
            else:
                libraries = [p for p in report["libraries"] if is_nvidia_library(p)]
                print(json.dumps(report | {"libraries": libraries}, indent=2))
                findings = run_findings(
                    report,
                    environment,
                    cuda=args.cuda is not None,
                    require_device=args.require_device,
                ) + needed_findings(needed)
    for finding in findings:
        print(f"{args.wheel.name}: {finding}", file=sys.stderr)
    return 1 if findings else 0


if __name__ == "__main__":
    sys.exit(main())
