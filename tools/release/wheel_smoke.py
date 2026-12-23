"""What an installed wheel does, printed as one JSON object.

tools/release/wheel_check.py runs this file with the interpreter of an
environment that holds the wheel and nothing of this repository. So it
imports the standard library, numpy and the wheel's own modules only.
"""

from __future__ import annotations

import importlib.metadata
import json
import re
from pathlib import Path

import lsfm
import numpy as np

_SHARED_OBJECT = re.compile(r"\.so(\.\d+)*$")


def main() -> None:
    modules = [name for name in lsfm.__all__ if name.startswith("le_")]
    for name in modules:
        getattr(lsfm, name)
    le_gpu = lsfm.le_gpu

    image = np.random.default_rng(7).integers(0, 256, (480, 640), dtype=np.uint8)
    gradients = {}
    for mode in ("cpu", "auto"):
        gradient = le_gpu.SwitchedGradient("sobel", 3, le_gpu.BackendPolicy(mode=mode))
        gradient.process(image)
        gradients[mode] = gradient

    # cuFFT is called on the device only.
    device = bool(le_gpu.cuda_available())
    matches = None
    device_backends: list[str] = []
    if device:
        on_device = le_gpu.SwitchedGradient(
            "sobel", 3, le_gpu.BackendPolicy(mode="cuda")
        )
        on_device.process(image)
        cpu = gradients["cpu"]
        filters = {}
        for mode in ("cpu", "cuda"):
            filters[mode] = le_gpu.SwitchedQuadratureLgf(
                policy=le_gpu.BackendPolicy(mode=mode)
            )
            filters[mode].process(image)
        device_backends = [on_device.backend, filters["cuda"].backend]
        # One limit for every response, from the size of the even one's values.
        limit = 1e-3 * np.abs(filters["cpu"].even).max()
        matches = bool(
            np.array_equal(on_device.gx, cpu.gx)
            and np.array_equal(on_device.gy, cpu.gy)
            and all(
                np.allclose(
                    getattr(filters["cuda"], response),
                    getattr(filters["cpu"], response),
                    rtol=0,
                    atol=limit,
                )
                for response in ("even", "odd_x", "odd_y")
            )
        )

    # Read last, so a library a call loads late is in the list.
    mapped = {
        line.split(maxsplit=5)[5].strip()
        for line in Path("/proc/self/maps").read_text().splitlines()
        if len(line.split(maxsplit=5)) == 6
    }
    report = {
        "version": importlib.metadata.version("lsfm"),
        "modules": modules,
        "libraries": sorted(path for path in mapped if _SHARED_OBJECT.search(path)),
        "device": device,
        "auto_backend": gradients["auto"].backend,
        "device_backends": device_backends,
        "device_matches_cpu": matches,
    }
    print(json.dumps(report))


if __name__ == "__main__":
    main()
