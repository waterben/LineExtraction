"""Make the bindings' extensions importable from the uv environment.

Bazel builds each extension `project_pybind_module` defines, with its `.pyi`
stub, against its own hermetic CPython. This copies both out of the build
into `build/bindings/` and writes a `.pth` file into the `.venv` naming that
directory, so pytest, mypy, a notebook kernel and an editor on the `.venv`
import each extension by its module name. The file names `python/` too, where
the repository has one, so a notebook kernel imports those packages without
editing `sys.path`:

    python3 -m tools.bazel.python.bridge [--bazel BIN] [--venv DIR] [--dest DIR] [BAZEL_FLAG...]

`make bindings-env` runs it, and `make setup`, `make test-py` and
`make typecheck-py` run that first.

Deliberate choices:

- The files are copied, not linked. `bazel-bin` follows the last build's
  configuration, so after `make sanitize-cpp` it names instrumented
  extensions, which cannot load into an uninstrumented interpreter. The paths
  come from `bazel cquery --output=files` under the flags given here, so the
  copies are always the configuration this build used.
- `bazel query` gets none of the flags. It takes no build option, so it
  refuses a configuration that only `build` defines, such as `--config=release`.
- The `.pth` file belongs to no distribution, so `uv sync` leaves it alone;
  only recreating the `.venv` removes it, and the next run writes it again.
- The extensions are found by the tag `project_pybind_module` puts on each
  `<name>_py` library, whose siblings `<name>` and `<name>_pyi` are the
  extension and its stub, so a new package's bindings need no entry here.
"""

from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
from collections.abc import Iterable, Sequence
from pathlib import Path

from tools.cpp import roots as cpp_roots

TAG = "project_pybind_module"
PTH = "bindings-bridge.pth"
# The repository's own Python packages, imported from the source tree.
PACKAGES = Path("python")
# What a build puts in the destination; anything else there is left alone.
COPIED = (".so", ".pyi")


def targets(libraries: Iterable[str]) -> list[str]:
    """The extension and stub labels beside each tagged `<name>_py` library."""
    found = []
    for label in libraries:
        if not label.endswith("_py"):
            raise SystemExit(f"{label} is tagged {TAG} but is not a <name>_py library")
        module = label.removesuffix("_py")
        found += [module, module + "_pyi"]
    return found


def install(files: Iterable[Path], dest: Path) -> list[str]:
    """Copy the built files into `dest`, replacing what an earlier run left there."""
    by_name: dict[str, Path] = {}
    for path in files:
        if path.name in by_name:
            raise SystemExit(
                f"two extensions build {path.name}: {by_name[path.name]} and {path}"
            )
        by_name[path.name] = path
    dest.mkdir(parents=True, exist_ok=True)
    for old in dest.iterdir():
        if old.is_file() and old.name.endswith(COPIED) and old.name not in by_name:
            old.unlink()
    for name, path in by_name.items():
        target = dest / name
        # Bazel's outputs are read-only, so a copy of one cannot be opened for
        # writing; replace it instead.
        target.unlink(missing_ok=True)
        shutil.copyfile(path, target)
        target.chmod(0o755 if name.endswith(".so") else 0o644)
    return sorted(by_name)


def write_pth(venv: Path, *directories: Path) -> Path:
    """Name each directory in a `.pth` file in the environment's site-packages."""
    found = sorted((venv / "lib").glob("python3*/site-packages"))
    if len(found) != 1:
        raise SystemExit(f"expected one site-packages under {venv}, found {len(found)}")
    pth = found[0] / PTH
    pth.write_text("".join(f"{path.resolve()}\n" for path in directories))
    return pth


def _bazel(bazel: str, *args: str) -> str:
    # Only stdout is captured, so Bazel's own error reaches the terminal.
    return subprocess.run(
        [bazel, *args], check=True, stdout=subprocess.PIPE, text=True
    ).stdout


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--bazel", default="bazel")
    parser.add_argument("--venv", type=Path, default=Path(".venv"))
    parser.add_argument("--dest", type=Path, default=Path("build/bindings"))
    args, flags = parser.parse_known_args(argv)

    universe = cpp_roots.universe(cpp_roots.read())
    query = f'attr(tags, "\\b{TAG}\\b", kind("py_library rule", {universe}))'
    libraries = _bazel(args.bazel, "query", query).split()
    labels = targets(libraries)
    if labels:
        subprocess.run([args.bazel, "build", *flags, *labels], check=True)
        execroot = Path(_bazel(args.bazel, "info", *flags, "execution_root").strip())
        outputs = _bazel(
            args.bazel, "cquery", *flags, "--output=files", " + ".join(labels)
        )
        files = [execroot / line for line in outputs.split()]
    else:
        files = []
    names = install(files, args.dest)
    packages = [PACKAGES] if PACKAGES.is_dir() else []
    pth = write_pth(args.venv, args.dest, *packages)
    print(f"{len(names)} file(s) in {args.dest}, named by {pth}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
