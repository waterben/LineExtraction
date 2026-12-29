"""Dataset and test image path resolution for Bazel and standalone builds.

Mirrors the C++ ``TestImages`` utility (``libs/utility/include/utility/test_images.hpp``)
and provides Pythonic access to the project's image datasets (windmill, BSDS500,
MDB stereo pairs, noise images, York Urban, Wireframe).

Typical usage::

    from lsfm.data import TestImages

    images = TestImages()
    img = cv2.imread(str(images.windmill()))

    # Iterate all BSDS500 images
    for path in images.bsds500():
        print(path)

    # Load a stereo pair
    left, right = images.stereo_pair("Adirondack", resolution="Q")
"""

from __future__ import annotations

import os
from pathlib import Path
from typing import TYPE_CHECKING, Iterator

if TYPE_CHECKING:
    import numpy as np


# ---------------------------------------------------------------------------
# Curated HPatches subsets for line-feature evaluation
# ---------------------------------------------------------------------------

#: Viewpoint-change sequences with strong architectural / structural content
#: (buildings, urban scenes, interiors) — well-suited for line matching.
HPATCHES_LINE_SEQUENCES: tuple[str, ...] = (
    "v_london",
    "v_coffeehouse",
    "v_underground",
    "v_yard",
    "v_grace",
    "v_wall",
    "v_churchill",
    "v_gardens",
    "v_artisans",
    "v_wapping",
)

#: All viewpoint-change sequences (harder than illumination for line matching).
HPATCHES_VIEWPOINT_SEQUENCES: tuple[str, ...] = (
    "v_abstract",
    "v_adam",
    "v_apprentices",
    "v_artisans",
    "v_astronautis",
    "v_azzola",
    "v_bark",
    "v_bees",
    "v_beyus",
    "v_bip",
    "v_bird",
    "v_birdwoman",
    "v_blueprint",
    "v_boat",
    "v_bricks",
    "v_busstop",
    "v_calder",
    "v_cartooncity",
    "v_charing",
    "v_churchill",
    "v_circus",
    "v_coffeehouse",
    "v_colors",
    "v_courses",
    "v_dirtywall",
    "v_dogman",
    "v_eastsouth",
    "v_feast",
    "v_fest",
    "v_gardens",
    "v_grace",
    "v_graffiti",
    "v_home",
    "v_laptop",
    "v_london",
    "v_machines",
    "v_man",
    "v_maskedman",
    "v_pomegranate",
    "v_posters",
    "v_samples",
    "v_soldiers",
    "v_strand",
    "v_sunseason",
    "v_tabletop",
    "v_talent",
    "v_tempera",
    "v_there",
    "v_underground",
    "v_vitro",
    "v_wall",
    "v_wapping",
    "v_war",
    "v_weapons",
    "v_woman",
    "v_wormhole",
    "v_wounded",
    "v_yard",
    "v_yuri",
)


# Supported image file extensions (lowercase, with dot).
_IMAGE_EXTENSIONS: frozenset[str] = frozenset(
    {".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"}
)


def _is_image(path: Path) -> bool:
    """Check whether *path* has a supported image extension.

    :param path: File path to check.
    :type path: Path
    :return: ``True`` if the suffix is a recognized image format.
    :rtype: bool
    """
    return path.suffix.lower() in _IMAGE_EXTENSIONS


def parse_middlebury_calibration(text: str) -> dict[str, object]:
    """Read the content of a Middlebury ``calib.txt``.

    :param text: The content of the file.
    :type text: str
    :return: Its values by name: ``cam0`` and ``cam1`` as 3x3 lists, the others
        as numbers, and ``focal_x``, ``focal_y``, ``offset_x`` and
        ``offset_y`` of ``cam0``.
    :rtype: dict[str, object]
    """
    result: dict[str, object] = {}
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        key, _, value = line.partition("=")
        key, value = key.strip(), value.strip()

        if key in ("cam0", "cam1"):
            # Parse matrix: [fx 0 cx; 0 fy cy; 0 0 1]
            result[key] = [
                [float(x) for x in row.split()] for row in value.strip("[]").split(";")
            ]
        else:
            try:
                result[key] = float(value)
            except ValueError:
                result[key] = value

    # Extract convenient intrinsic fields from cam0
    if "cam0" in result:
        cam0 = result["cam0"]
        result["focal_x"] = cam0[0][0]  # type: ignore[index]
        result["focal_y"] = cam0[1][1]  # type: ignore[index]
        result["offset_x"] = cam0[0][2]  # type: ignore[index]
        result["offset_y"] = cam0[1][2]  # type: ignore[index]

    return result


class TestImages:
    """Resolve test image paths across Bazel runfiles and standalone layouts.

    The resolver searches in the following order:

    1. **Bazel runfiles** — when ``RUNFILES_DIR`` is set (``bazel test`` / ``bazel run``).
    2. **Workspace-relative paths** — ``resources/``, ``resources/datasets/``,
       and several ``../`` variants so it works from ``build/bin/`` as well.

    :param argv0: Optional ``sys.argv[0]`` for executable-relative resolution.
    :type argv0: str or None

    .. note::
       Name starts with ``Test`` for parity with C++ ``TestImages``.
       The class is intentionally **not** a singleton; you can create several
       instances with different *argv0* values in tests.

    Example::

        images = TestImages()
        path = images.windmill()
        assert path.exists()
    """

    __test__ = False  # prevent pytest collection

    def __init__(self, argv0: str | None = None) -> None:
        self._argv0: str = argv0 or ""
        self._search_paths: list[Path] = []
        # The BSDS500 repository's image folders: its files lie in ``BSDS500/``
        self._bsds500_paths: list[Path] = []
        self._detect_search_paths()

    # ------------------------------------------------------------------
    # Convenience accessors
    # ------------------------------------------------------------------

    def windmill(self) -> Path:
        """Return the path to ``windmill.jpg``.

        :return: Resolved path to the windmill test image.
        :rtype: Path
        """
        return self.get("windmill.jpg")

    def office(self) -> Path:
        """Return the path to ``office.png``.

        :return: Resolved path to the office photo test image.
        :rtype: Path
        """
        return self.get("office.png")

    def step_line(self) -> Path:
        """Return the path to ``step_line.png``.

        Step-function line image for edge / sub-pixel accuracy tests.

        :return: Resolved path to the step line test image.
        :rtype: Path
        """
        return self.get("step_line.png")

    def synthetic_simple(self) -> Path:
        """Return the path to ``synthetic_simple.png``.

        Single hexagon with no noise and 6 known ground truth segments.

        :return: Resolved path to the synthetic simple test image.
        :rtype: Path
        """
        return self.get("synthetic_simple.png")

    def synthetic_challenge(self) -> Path:
        """Return the path to ``synthetic_challenge.png``.

        Eight shapes with varying contrast and Gaussian noise (σ = 5),
        comprising 31 known ground truth segments.

        :return: Resolved path to the synthetic challenge test image.
        :rtype: Path
        """
        return self.get("synthetic_challenge.png")

    def noise(self, name: str) -> Path:
        """Return the path to an image in the *noise* dataset.

        :param name: Image filename, e.g. ``"bike.png"``.
        :type name: str
        :return: Resolved path.
        :rtype: Path
        """
        return self.get(f"noise/{name}")

    def noise_images(self) -> Iterator[Path]:
        """Yield all images in the *noise* dataset directory.

        :return: Iterator of resolved image paths.
        :rtype: Iterator[Path]
        """
        yield from self._iter_images("noise")

    def bsds500(
        self, name: str | None = None, split: str = ""
    ) -> Path | Iterator[Path]:
        """Access BSDS500 images.

        When *name* is given, return the single resolved path.
        When *name* is ``None``, return an iterator over **all** images
        (optionally filtered by *split*).

        :param name: Image filename, e.g. ``"100007.jpg"``.  ``None`` to iterate.
        :type name: str or None
        :param split: Dataset split — ``"train"``, ``"test"``, ``"val"``, or ``""``
            for the flat directory.
        :type split: str
        :return: Resolved path or iterator of paths.
        :rtype: Path or Iterator[Path]
        """
        if name is not None:
            subpath = f"BSDS500/{split}/{name}" if split else f"BSDS500/{name}"
            return self.get(subpath)
        subdir = f"BSDS500/{split}" if split else "BSDS500"
        return self._iter_images(subdir)

    def york_urban(self, name: str | None = None) -> Path | Iterator[Path]:
        """Access York Urban Line Segment Database images.

        When *name* is given, return the single resolved path.
        When *name* is ``None``, return an iterator over **all** images.

        :param name: Image filename, e.g. ``"P1010001.jpg"``.  ``None`` to iterate.
        :type name: str or None
        :return: Resolved path or iterator of paths.
        :rtype: Path or Iterator[Path]

        .. note::
           Requires the dataset to be downloaded first:
           ``./tools/scripts/setup_york_urban.sh``
        """
        if name is not None:
            return self.get(f"YorkUrban/images/{name}")
        return self._iter_images("YorkUrban/images")

    def wireframe(self, name: str | None = None) -> Path | Iterator[Path]:
        """Access Wireframe dataset images (Huang et al., CVPR 2018).

        When *name* is given, return the single resolved path.
        When *name* is ``None``, return an iterator over **all** images.

        :param name: Image filename, e.g. ``"00031546.jpg"``.  ``None`` to iterate.
        :type name: str or None
        :return: Resolved path or iterator of paths.
        :rtype: Path or Iterator[Path]

        .. note::
           Requires the dataset to be downloaded first:
           ``./tools/scripts/setup_wireframe.sh``
        """
        if name is not None:
            return self.get(f"Wireframe/images/{name}")
        return self._iter_images("Wireframe/images")

    def ground_truth_csv(self, name: str) -> Path:
        """Return the path to a ground truth CSV file.

        :param name: CSV filename, e.g. ``"york_urban_gt.csv"``
            or ``"wireframe_gt.csv"``.
        :type name: str
        :return: Resolved path to the CSV file.
        :rtype: Path
        """
        return self.get(f"ground_truth/{name}")

    def hpatches_pair(
        self, sequence: str, target_idx: int = 2
    ) -> tuple[Path, Path, np.ndarray]:
        """Return reference image, target image, and ground-truth homography.

        Each HPatches sequence contains images ``1.ppm``-``6.ppm`` and
        homography files ``H_1_2``-``H_1_6``.

        :param sequence: Sequence name, e.g. ``"v_bark"`` or ``"i_dc"``.
        :type sequence: str
        :param target_idx: Target image index (2-6). Defaults to 2.
        :type target_idx: int
        :return: Tuple of ``(reference_path, target_path, homography_3x3)``.
        :rtype: tuple[Path, Path, numpy.ndarray]
        :raises FileNotFoundError: If the sequence or homography is not found.
        :raises ValueError: If *target_idx* is not in [2, 6].

        .. note::
           Requires the dataset to be downloaded first:
           ``./tools/scripts/setup_hpatches.sh``
        """
        if not 2 <= target_idx <= 6:
            msg = f"target_idx must be in [2, 6], got {target_idx}"
            raise ValueError(msg)
        import numpy as np

        ref = self.get(f"HPatches/{sequence}/1.ppm")
        tgt = self.get(f"HPatches/{sequence}/{target_idx}.ppm")
        h_file = self.get(f"HPatches/{sequence}/H_1_{target_idx}")
        h_mat = np.loadtxt(h_file, dtype=np.float64).reshape(3, 3)
        return ref, tgt, h_mat

    def hpatches_sequences(self, category: str = "") -> Iterator[str]:
        """Yield available HPatches sequence names.

        :param category: Filter by ``"i"`` (illumination), ``"v"`` (viewpoint),
            or ``""`` for all.
        :type category: str
        :return: Iterator of sequence name strings.
        :rtype: Iterator[str]

        .. note::
           Requires the dataset to be downloaded first:
           ``./tools/scripts/setup_hpatches.sh``
        """
        for base in self._search_paths:
            d = base / "HPatches"
            if d.is_dir():
                for child in sorted(d.iterdir()):
                    if child.is_dir() and child.name.startswith(("i_", "v_")):
                        if not category or child.name.startswith(f"{category}_"):
                            yield child.name
                return

    def stereo_pair(self, scene: str, resolution: str = "H") -> tuple[Path, Path]:
        """Return the left/right image paths for an MDB stereo scene.

        :param scene: Scene name, e.g. ``"Adirondack"``.
        :type scene: str
        :param resolution: ``"Q"`` (quarter), ``"H"`` (half), ``"F"`` (full).
        :type resolution: str
        :return: Tuple of ``(left, right)`` image paths.
        :rtype: tuple[Path, Path]
        :raises FileNotFoundError: If neither left nor right image can be found.
        """
        res_dir = f"MDB/MiddEval3-{resolution}"
        left = self._resolve_any(
            f"{res_dir}/{scene}/im0.png",
            f"{res_dir}/{scene}.png",
        )
        right = self._resolve_any(
            f"{res_dir}/{scene}/im1.png",
        )
        return left, right

    def stereo_calibration(
        self, scene: str, resolution: str = "H"
    ) -> dict[str, object]:
        """Load MDB stereo calibration data for a scene.

        Reads ``calib.txt`` which contains::

            cam0=[fx 0 cx; 0 fy cy; 0 0 1]
            cam1=[fx 0 cx; 0 fy cy; 0 0 1]
            doffs=...
            baseline=...
            width=...
            height=...
            ndisp=...

        :param scene: Scene name, e.g. ``"Adirondack"``.
        :type scene: str
        :param resolution: ``"Q"`` (quarter), ``"H"`` (half), ``"F"`` (full).
        :type resolution: str
        :return: Dict with keys ``"cam0"`` (3x3 list of lists), ``"cam1"`` (3x3 list of lists),
            ``"focal_x"``, ``"focal_y"``, ``"offset_x"``, ``"offset_y"``,
            ``"doffs"``, ``"baseline"``, ``"width"``, ``"height"``, ``"ndisp"``.
        :rtype: dict[str, object]
        :raises FileNotFoundError: If calib.txt is not found.

        .. note::
           Requires the dataset to be downloaded with stereo support:
           ``./tools/scripts/setup_mdb_dataset.sh``
        """
        res_dir = f"MDB/MiddEval3-{resolution}"
        calib_path = self._resolve_any(f"{res_dir}/{scene}/calib.txt")

        return parse_middlebury_calibration(calib_path.read_text(encoding="utf-8"))

    def stereo_camera_pair(
        self, scene: str, resolution: str = "H"
    ) -> tuple[object, object]:
        """Construct calibrated Camera objects for an MDB stereo pair.

        The left camera is at the origin; the right camera is shifted
        along the x-axis by ``baseline`` (in world units).

        :param scene: Scene name, e.g. ``"Adirondack"``.
        :type scene: str
        :param resolution: ``"Q"`` (quarter), ``"H"`` (half), ``"F"`` (full).
        :type resolution: str
        :return: Tuple of ``(cam_left, cam_right)`` Camera objects.
        :rtype: tuple[Camera, Camera]
        :raises FileNotFoundError: If calibration data is not available.

        .. note::
           Requires ``le_geometry`` module to be importable.
        """
        import le_geometry

        calib = self.stereo_calibration(scene, resolution)
        fx = calib["focal_x"]
        fy = calib["focal_y"]
        cx = calib["offset_x"]
        cy = calib["offset_y"]
        w = calib.get("width", 0)
        h = calib.get("height", 0)
        baseline = calib.get("baseline", 0)
        doffs = calib.get("doffs", 0)

        cam_left = le_geometry.Camera_f64(
            focal_x=fx,
            focal_y=fy,
            offset_x=cx,
            offset_y=cy,
            width=w,
            height=h,
        )
        # Right camera: shifted along x by baseline, cx adjusted by doffs
        cam1 = calib.get("cam1")
        if cam1 is not None:
            rx_offset = cam1[0][2]
        else:
            rx_offset = cx + doffs

        cam_right = le_geometry.Camera_f64(
            focal_x=fx,
            focal_y=fy,
            offset_x=rx_offset,
            offset_y=cy,
            width=w,
            height=h,
            tx=baseline,
        )
        return cam_left, cam_right

    def stereo_scenes(self, resolution: str = "H") -> Iterator[str]:
        """Yield available MDB scene names for a given resolution.

        :param resolution: ``"Q"``, ``"H"``, or ``"F"``.
        :type resolution: str
        :return: Iterator of scene name strings.
        :rtype: Iterator[str]
        """
        res_dir = f"MDB/MiddEval3-{resolution}"
        for base in self._search_paths:
            d = base / res_dir
            if d.is_dir():
                for child in sorted(d.iterdir()):
                    if child.is_file() and _is_image(child):
                        yield child.stem
                    elif child.is_dir():
                        yield child.name
                return

    # ------------------------------------------------------------------
    # ETH3D multi-view scenes
    # ------------------------------------------------------------------

    def eth3d_scenes(self) -> list[str]:
        """Return the names of available ETH3D scenes.

        A scene is considered available when its directory contains both
        a ``cameras.json`` file and an ``images/`` subdirectory.

        :return: Sorted list of scene name strings.
        :rtype: list[str]

        .. note::
           Requires the dataset to be downloaded first:
           ``./tools/scripts/setup_eth3d.sh``
        """
        scenes: list[str] = []
        for base in self._search_paths:
            d = base / "ETH3D"
            if d.is_dir():
                for child in sorted(d.iterdir()):
                    if (
                        child.is_dir()
                        and (child / "cameras.json").is_file()
                        and (child / "images").is_dir()
                    ):
                        scenes.append(child.name)
                if scenes:
                    return scenes
        return scenes

    def eth3d_scene(self, name: str) -> dict[str, Path]:
        """Return paths for an ETH3D scene.

        :param name: Scene name, e.g. ``"courtyard"`` or ``"delivery_area"``.
        :type name: str
        :return: Dict with keys ``"scene_dir"``, ``"cameras_json"``,
            ``"images_dir"``, and ``"colmap_dir"`` (path to the
            ``dslr_calibration_undistorted/`` COLMAP model).
        :rtype: dict[str, Path]
        :raises FileNotFoundError: If the scene directory or required
            files are not found.

        .. note::
           Requires the dataset to be downloaded first:
           ``./tools/scripts/setup_eth3d.sh``
        """
        for base in self._search_paths:
            scene_dir = base / "ETH3D" / name
            cam_json = scene_dir / "cameras.json"
            images_dir = scene_dir / "images"
            colmap_dir = scene_dir / "dslr_calibration_undistorted"
            if cam_json.is_file() and images_dir.is_dir():
                result: dict[str, Path] = {
                    "scene_dir": scene_dir.resolve(),
                    "cameras_json": cam_json.resolve(),
                    "images_dir": images_dir.resolve(),
                }
                if colmap_dir.is_dir():
                    result["colmap_dir"] = colmap_dir.resolve()
                return result

        searched = "\n  ".join(str(p / "ETH3D" / name) for p in self._search_paths)
        raise FileNotFoundError(
            f"ETH3D scene '{name}' not found.\nSearched in:\n  {searched}"
        )

    # ------------------------------------------------------------------
    # Generic resolver
    # ------------------------------------------------------------------

    def get(self, relative_path: str) -> Path:
        """Resolve *relative_path* against the known search paths.

        :param relative_path: Path relative to a dataset root,
            e.g. ``"windmill.jpg"`` or ``"BSDS500/100007.jpg"``.
        :type relative_path: str
        :return: Absolute path to the file.
        :rtype: Path
        :raises FileNotFoundError: If the file cannot be found in any search path.
        """
        for candidate in self._candidates(relative_path):
            if candidate.exists():
                return candidate.resolve()

        searched = "\n  ".join(str(p) for p in self._search_paths)
        raise FileNotFoundError(
            f"Test image not found: {relative_path}\nSearched in:\n  {searched}"
        )

    @property
    def search_paths(self) -> list[Path]:
        """Return the list of directories being searched (read-only copy).

        :return: List of search path directories.
        :rtype: list[Path]
        """
        return list(self._search_paths)

    @staticmethod
    def is_bazel_run() -> bool:
        """Check whether the process is running under ``bazel test`` / ``bazel run``.

        :return: ``True`` when Bazel runfiles environment variables are set.
        :rtype: bool
        """
        return (
            os.environ.get("RUNFILES_DIR") is not None
            or os.environ.get("RUNFILES_MANIFEST_FILE") is not None
        )

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _detect_search_paths(self) -> None:
        """Populate ``_search_paths`` from runfiles and filesystem probing."""
        self._search_paths.clear()
        self._bsds500_paths.clear()

        # 1. Bazel runfiles
        if self.is_bazel_run():
            runfiles_dir = os.environ.get("RUNFILES_DIR", "")
            if runfiles_dir:
                rd = Path(runfiles_dir)
                # The BSDS500 repository, whose directory name is the
                # canonical one Bazel gives it
                for repository in sorted(rd.iterdir()) if rd.is_dir() else []:
                    images = (repository / "BSDS500" / "data" / "images").resolve()
                    if images.is_dir():
                        self._bsds500_paths.append(images)
                # Try both the WORKSPACE repo name and the Bzlmod canonical
                # name (_main) so this works with either.
                for repo in ("line_extraction", "_main"):
                    # Local resources (windmill.jpg, etc.)
                    self._add_if_exists(rd / repo / "resources")
                    # Local datasets (HPatches, MDB, YorkUrban, Wireframe, …)
                    self._add_if_exists(rd / repo / "resources" / "datasets")
            else:
                # Manifest-only mode (common on Windows): parse
                # RUNFILES_MANIFEST_FILE to resolve runfile paths.
                self._add_manifest_paths()

        # 2. Relative to cwd (works for standalone and manual runs)
        relative_paths = [
            "resources",
            "resources/datasets",
            "../resources",
            "../resources/datasets",
            "../../resources",
            "../../resources/datasets",
            "../../../resources",
            "../../../resources/datasets",
        ]
        for rel in relative_paths:
            self._add_if_exists(Path(rel))

        # 3. Relative to executable (if argv0 given)
        if self._argv0:
            exe_dir = Path(self._argv0).parent
            if exe_dir != Path("."):
                for rel in relative_paths:
                    self._add_if_exists(exe_dir / rel)

    def _add_manifest_paths(self) -> None:
        """Derive search paths from ``RUNFILES_MANIFEST_FILE``.

        The manifest is a plain-text file where each line maps a runfiles-
        relative path to an absolute filesystem path, separated by a space::

            _main/resources/windmill.jpg /abs/path/to/windmill.jpg
            +_repo_rules+bsds500/BSDS500/data/images/test/100007.jpg /abs/...

        The directory of each known prefix is added to the search paths, that
        of the BSDS500 images to those for names under ``BSDS500/``.

        :meta private:
        """
        manifest = os.environ.get("RUNFILES_MANIFEST_FILE", "")
        if not manifest or not Path(manifest).is_file():
            return

        try:
            with open(manifest, encoding="utf-8") as fp:
                for raw_line in fp:
                    runpath, _, fspath = raw_line.rstrip("\n").partition(" ")
                    repository, _, inside = runpath.partition("/")
                    if not fspath:
                        continue
                    if inside.startswith("BSDS500/data/images/"):
                        prefix, found = "BSDS500/data/images/", self._bsds500_paths
                    elif repository not in ("_main", "line_extraction"):
                        continue
                    elif inside.startswith("resources/datasets/"):
                        prefix, found = "resources/datasets/", self._search_paths
                    elif inside.startswith("resources/"):
                        prefix, found = "resources/", self._search_paths
                    else:
                        continue
                    # The directory of the prefix: fspath without what follows it
                    suffix = inside[len(prefix) :]
                    base = Path(fspath[: -len(suffix)] if suffix else fspath).resolve()
                    if base.is_dir() and base not in found:
                        found.append(base)
        except OSError:
            pass

    def _add_if_exists(self, path: Path) -> None:
        """Append *path* to search paths if it is an existing directory.

        :param path: Directory to check and potentially add.
        :type path: Path
        """
        resolved = path.resolve()
        if resolved.is_dir() and resolved not in self._search_paths:
            self._search_paths.append(resolved)

    def _candidates(self, relative_path: str) -> Iterator[Path]:
        """Yield the paths *relative_path* may have, in the order of the search.

        :param relative_path: Path relative to a dataset root.
        :type relative_path: str
        :return: Candidates, which need not exist.
        :rtype: Iterator[Path]
        """
        for base in self._search_paths:
            yield base / relative_path
        parts = Path(relative_path).parts
        if parts[:1] == ("BSDS500",):
            for images in self._bsds500_paths:
                yield images.joinpath(*parts[1:])

    def _iter_images(self, subdir: str) -> Iterator[Path]:
        """Yield all image files under *subdir* in the first matching search path.

        :param subdir: Subdirectory relative to a dataset root.
        :type subdir: str
        :return: Iterator of resolved image paths, sorted alphabetically.
        :rtype: Iterator[Path]
        """
        for d in self._candidates(subdir):
            if d.is_dir():
                yield from sorted(
                    p for p in d.iterdir() if p.is_file() and _is_image(p)
                )
                return

    def _resolve_any(self, *relative_paths: str) -> Path:
        """Try multiple relative paths and return the first match.

        :param relative_paths: One or more relative paths to try.
        :type relative_paths: str
        :return: The first successfully resolved path.
        :rtype: Path
        :raises FileNotFoundError: If none of the paths resolve.
        """
        for rel in relative_paths:
            for base in self._search_paths:
                candidate = base / rel
                if candidate.exists():
                    return candidate.resolve()

        searched = "\n  ".join(str(p) for p in self._search_paths)
        tried = ", ".join(relative_paths)
        raise FileNotFoundError(f"None of [{tried}] found.\nSearched in:\n  {searched}")
