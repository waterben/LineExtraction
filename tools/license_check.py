#!/usr/bin/env python3
"""Check that no core target depends on non-permissive third-party code.

Core targets are every target under ``//libs/...`` that is not tagged
``contrib``, plus the ``//python:lsfm_wheel`` wheel. The check asks Bazel
(``cquery``, for the host platform) for their transitive dependencies and
fails if any of them is one of the non-permissive targets listed in
``FORBIDDEN``. A query error fails the check too. See docs/LICENSES.md for the
rule and the ledger behind the list.

Usage (from the workspace root)::

    python3 tools/license_check.py            # uses `bazel` from PATH
    python3 tools/license_check.py --bazel bazelisk

Exit status is 0 when the core is clean, 1 when a forbidden dependency is
found and 2 when the Bazel query itself fails.
"""

from __future__ import annotations

import argparse
import subprocess
import sys

# Label patterns (Bazel query target patterns) that core targets must not
# reach. Keep in sync with docs/LICENSES.md.
FORBIDDEN: dict[str, str] = {
    "//third-party/contrib/...": "AGPL / all-rights-reserved / research-only / academic code",
    "//libs/lsd:lib_lsd_contrib": "wrapper around third-party/contrib/lsd_external",
    "//libs/imgproc:lib_imgproc_contrib": "wrapper around third-party/contrib",
    "//third-party/qplot/...": "QCustomPlot, GPL-3.0",
    "//third-party/qplot3d/...": "QwtPlot3D with GL2PS (LGPL option); GUI only",
    "@opencv_contrib//:xfeatures2d": "contains patented algorithms; examples only",
}

# pybind_extension also creates an alias and a copy_file target (the .pyd copy
# for Windows) for each module, and neither takes tags. They only forward to the
# tagged .so, which is checked itself, so they are left out.
CORE = (
    "(//libs/..."
    " except attr(tags, 'contrib', //libs/...)"
    " except kind('alias', //libs/...)"
    " except attr(name, '_copy_so_to_pyd$', //libs/...))"
    " + //python:lsfm_wheel"
)


def build_query() -> str:
    """Return the Bazel query that lists forbidden dependencies of the core.

    :return: The query expression.
    :rtype: str
    """
    forbidden = " + ".join(FORBIDDEN)
    return f"deps({CORE}) intersect ({forbidden})"


def run_query(bazel: str, query: str) -> list[str]:
    """Run ``bazel cquery`` and return the labels it prints.

    :param bazel: Bazel executable.
    :type bazel: str
    :param query: Query expression.
    :type query: str
    :return: Sorted labels in the result.
    :rtype: list[str]
    :raises subprocess.CalledProcessError: If the query fails.
    """
    # cquery, not query: query also follows select() branches for other
    # platforms (OpenCV's Android code needs an NDK) and then only succeeds
    # with --keep_going, which also hides real loading errors and would let a
    # partial graph pass. cquery resolves selects for the host platform, the
    # one the wheel is built for, and fails on any error.
    result = subprocess.run(
        [bazel, "cquery", "--output=label", query],
        check=False,
        capture_output=True,
        text=True,
    )
    if result.returncode != 0:
        sys.stderr.write(result.stderr)
        raise subprocess.CalledProcessError(result.returncode, result.args)
    # cquery prints "label (configuration)"; keep the label.
    labels = {
        line.split(" ", 1)[0] for line in result.stdout.splitlines() if line.strip()
    }
    return sorted(labels)


def explain(bazel: str, label: str) -> str:
    """Return one dependency path from the core to ``label``.

    :param bazel: Bazel executable.
    :type bazel: str
    :param label: The forbidden label that was reached.
    :type label: str
    :return: The path, one label per line, or an empty string.
    :rtype: str
    """
    result = subprocess.run(
        [bazel, "cquery", "--output=label", f"somepath({CORE}, {label})"],
        check=False,
        capture_output=True,
        text=True,
    )
    return "\n".join(
        line.split(" ", 1)[0] for line in result.stdout.splitlines() if line.strip()
    )


def main() -> int:
    """Run the check.

    :return: Process exit status.
    :rtype: int
    """
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--bazel", default="bazel", help="Bazel executable")
    args = parser.parse_args()

    try:
        hits = run_query(args.bazel, build_query())
    except subprocess.CalledProcessError:
        print("license check: bazel query failed", file=sys.stderr)
        return 2

    if not hits:
        print("license check: core targets reach no non-permissive code")
        return 0

    print("license check: core targets depend on non-permissive code:")
    for label in hits:
        reason = next(
            (
                why
                for pat, why in FORBIDDEN.items()
                if label.startswith(pat.rstrip(".").rstrip("/"))
            ),
            "",
        )
        print(f"  {label}  ({reason})")
        path = explain(args.bazel, label)
        if path:
            print("    path: " + " -> ".join(path.splitlines()))
    return 1


if __name__ == "__main__":
    sys.exit(main())
