#!/usr/bin/env python3
"""Check that no core target and no wheel holds code its license forbids.

Core targets are every target under ``//libs/...`` that is not tagged
``contrib``, plus the ``//python:lsfm_wheel`` wheel. The
``//python:lsfm_analyzer_wheel`` wheel is held to the same list. The check asks
Bazel (``cquery``, for the host platform) for their transitive dependencies and
fails if any of them is one of the non-permissive targets listed in
``FORBIDDEN``. The ``//python:lsfm_contrib_wheel`` wheel may hold contrib code
whose terms allow passing it on, and nothing listed in
``FORBIDDEN_IN_CONTRIB_WHEEL``. A query error fails the check too. See
docs/LICENSES.md for the rules and the ledger behind the lists.

Usage (from the workspace root)::

    python3 tools/license_check.py            # uses `bazel` from PATH
    python3 tools/license_check.py --bazel bazelisk

Exit status is 0 when core and wheels are clean, 1 when a forbidden dependency is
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
    "//libs/imgproc:lib_imgproc_susan": "wrapper around SUSAN",
    "//libs/lsd:lib_lsd_susan": "LsdEL with the SUSAN gradient",
    "//libs/imgproc:lib_imgproc_contrib": "wrapper around third-party/contrib",
    "//third-party/qplot/...": "QCustomPlot, GPL-3.0",
    "//third-party/qplot3d/...": "QwtPlot3D with GL2PS (LGPL option); GUI only",
    "@opencv_contrib//:xfeatures2d": "contains patented algorithms; examples only",
}

# Code the contrib wheel must not hold: MATLAB Coder's output is for academic use.
FORBIDDEN_IN_CONTRIB_WHEEL: dict[str, str] = {
    "//third-party/contrib/matlab_coder/...": "MATLAB Coder output, academic use",
    "//libs/imgproc:lib_imgproc_contrib": "wrapper around it",
    "//third-party/qplot/...": FORBIDDEN["//third-party/qplot/..."],
    "//third-party/qplot3d/...": FORBIDDEN["//third-party/qplot3d/..."],
    "@opencv_contrib//:xfeatures2d": FORBIDDEN["@opencv_contrib//:xfeatures2d"],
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

# What each check covers: its name, the targets it starts from and what they
# must not reach.
CHECKS: tuple[tuple[str, str, dict[str, str]], ...] = (
    ("core targets", CORE, FORBIDDEN),
    ("the analyzer wheel", "//python:lsfm_analyzer_wheel", FORBIDDEN),
    (
        "the contrib wheel",
        "//python:lsfm_contrib_wheel",
        FORBIDDEN_IN_CONTRIB_WHEEL,
    ),
)


def build_query(targets: str, forbidden: dict[str, str]) -> str:
    """Return the Bazel query that lists forbidden dependencies of targets.

    :param targets: Query expression of the targets to check.
    :type targets: str
    :param forbidden: The patterns they must not reach, with the reasons.
    :type forbidden: dict[str, str]
    :return: The query expression.
    :rtype: str
    """
    return f"deps({targets}) intersect ({' + '.join(forbidden)})"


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


def explain(bazel: str, targets: str, label: str) -> str:
    """Return one dependency path from the checked targets to ``label``.

    :param bazel: Bazel executable.
    :type bazel: str
    :param targets: Query expression of the checked targets.
    :type targets: str
    :param label: The forbidden label that was reached.
    :type label: str
    :return: The path, one label per line, or an empty string.
    :rtype: str
    """
    result = subprocess.run(
        [bazel, "cquery", "--output=label", f"somepath({targets}, {label})"],
        check=False,
        capture_output=True,
        text=True,
    )
    return "\n".join(
        line.split(" ", 1)[0] for line in result.stdout.splitlines() if line.strip()
    )


def check(bazel: str, name: str, targets: str, forbidden: dict[str, str]) -> int:
    """Run one check and print its result.

    :param bazel: Bazel executable.
    :type bazel: str
    :param name: What is checked, for the messages.
    :type name: str
    :param targets: Query expression of the targets to check.
    :type targets: str
    :param forbidden: The patterns they must not reach, with the reasons.
    :type forbidden: dict[str, str]
    :return: 0 when clean, 1 on a forbidden dependency, 2 when a query fails.
    :rtype: int
    """
    try:
        hits = run_query(bazel, build_query(targets, forbidden))
    except subprocess.CalledProcessError:
        print("license check: bazel query failed", file=sys.stderr)
        return 2

    if not hits:
        print(f"license check: no forbidden code in {name}")
        return 0

    print(f"license check: forbidden code in {name}:")
    for label in hits:
        reason = next(
            (
                why
                for pat, why in forbidden.items()
                if label.startswith(pat.rstrip(".").rstrip("/"))
            ),
            "",
        )
        print(f"  {label}  ({reason})")
        path = explain(bazel, targets, label)
        if path:
            print("    path: " + " -> ".join(path.splitlines()))
    return 1


def main() -> int:
    """Run every check.

    :return: Process exit status.
    :rtype: int
    """
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--bazel", default="bazel", help="Bazel executable")
    args = parser.parse_args()

    return max(check(args.bazel, *entry) for entry in CHECKS)


if __name__ == "__main__":
    sys.exit(main())
