#!/usr/bin/env python3
"""Optimize LSD detector parameters over image databases to determine presets.

This script runs parameter optimization for all 9 LSD detectors, and for the
``LsdEL`` variants of the line analyzer, using ground truth line segment
annotations from the York Urban and/or Wireframe datasets. Every detector tries
random samples of its whole search space, and then as many again near the best
ones. Three of all samples become its presets:

- **Balanced** — the best **F1** (harmonic mean of P and R), among the samples that
  give no more than ``--max-lines`` lines per image
- **Accurate** — the best **Recall** (find all lines) among the samples that keep a
  share of the precision of "balanced" (``--min-precision-share``)
- **Fast** — the best **Precision** (fewer, confident lines) among the samples
  that still find a share of the lines "balanced" finds (``--min-recall-share``),
  within ``--max-lines`` too

Recall or precision alone would choose a sample that finds almost everything or
almost nothing.

``--measure`` says what precision and recall count. ``coverage`` compares lengths
and suits ground truth that marks every line. ``endpoints`` compares whole segments
and suits any other: York Urban's own annotation and Wireframe mark only the main
lines, so there every other line a detector finds counts as wrong.

The optimization uses ``RandomSearchStrategy`` with configurable sample counts
since grid search over 5–8 parameters is intractable.

Usage::

    # Quick test on one detector
    bazel run -c opt //evaluation/python:optimize_presets -- \\
        --ground-truth $PWD/resources/datasets/ground_truth/york_urban_gt.csv \\
        --image-dir $PWD/resources/datasets/YorkUrban/images \\
        --detectors LsdFGioi --samples 50

    # Full optimization on all detectors, as for the shipped presets
    bazel run -c opt //evaluation/python:optimize_presets -- \\
        --ground-truth \\
            $PWD/resources/datasets/ground_truth/york_urban_lines_train_gt.csv \\
        --image-dir $PWD/resources/datasets/YorkUrban/images \\
        --measure coverage --max-lines 400 \\
        --samples 500 --jobs 4 --output $PWD/resources/presets/lsd_presets.json

    # Multiple ground truth files (combined evaluation)
    bazel run -c opt //evaluation/python:optimize_presets -- \\
        --ground-truth $PWD/resources/datasets/ground_truth/york_urban_gt.csv \\
                       $PWD/resources/datasets/ground_truth/wireframe_gt.csv \\
        --image-dir $PWD/resources/datasets/YorkUrban/images \\
                    $PWD/resources/datasets/Wireframe/images \\
        --samples 300

    # Score existing presets on photos the search did not see, without a search
    bazel run -c opt //evaluation/python:optimize_presets -- \\
        --ground-truth \\
            $PWD/resources/datasets/ground_truth/york_urban_lines_test_gt.csv \\
        --image-dir $PWD/resources/datasets/YorkUrban/images \\
        --measure coverage --jobs 4 \\
        --score $PWD/resources/presets/lsd_presets.json

Output:
    JSON file with optimized parameter presets per detector and profile, or a table
    with ``--score``.
"""

from __future__ import annotations

import argparse
import json
import logging
import multiprocessing
import secrets
import sys
import time
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image

# cv2 is only needed for --refine (gradient computation).
# Lazy import avoids hard dependency on opencv-python pip package.
_cv2: Any = None


def _ensure_cv2() -> Any:
    """Lazy-import cv2 on first use (needed only for --refine)."""
    global _cv2  # noqa: PLW0603
    if _cv2 is None:
        import cv2 as _cv2_mod

        _cv2 = _cv2_mod
    return _cv2


# ---------------------------------------------------------------------------
# Lazy imports for pybind11 modules (only available under Bazel or after build)
# ---------------------------------------------------------------------------

_le_algorithm = None
_le_geometry = None
_le_lsd = None
_le_lsd_contrib = None
_el_variants = None


def _import_modules() -> None:
    """Import native pybind11 modules lazily.

    This avoids import errors when the script is analyzed by linters
    or run outside of the Bazel environment.
    """
    global _le_algorithm, _le_geometry, _le_lsd, _le_lsd_contrib, _el_variants  # noqa: PLW0603
    if _le_algorithm is not None:
        return
    import le_algorithm
    import le_geometry
    import le_lsd

    _le_algorithm = le_algorithm
    _le_geometry = le_geometry
    _le_lsd = le_lsd

    # LsdFGioi and LsdEDLZ wrap non-MIT third-party code and live in the
    # optional le_lsd_contrib module.
    try:
        import le_lsd_contrib  # type: ignore[import-untyped]
    except ImportError:
        _le_lsd_contrib = None
    else:
        _le_lsd_contrib = le_lsd_contrib

    # So do the LsdEL variants of the line analyzer, for the SUSAN gradient.
    try:
        import el_variants
    except ImportError:
        _el_variants = None
    else:
        _el_variants = el_variants


def _detector_class(cls_name: str) -> Any:
    """Look up a detector class in ``le_lsd``, ``le_lsd_contrib``, ``el_variants``.

    :param cls_name: Python class name, e.g. ``"LsdCC_f64"``.
    :type cls_name: str
    :return: The detector class.
    :raises AttributeError: If no module provides the class.
    """
    for module in (_le_lsd, _le_lsd_contrib, _el_variants):
        if hasattr(module, cls_name):
            return getattr(module, cls_name)
    raise AttributeError(
        f"{cls_name} is in none of le_lsd, le_lsd_contrib and el_variants"
        " (the last two hold non-MIT code and are optional)"
    )


# ---------------------------------------------------------------------------
# Logging
# ---------------------------------------------------------------------------

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(message)s",
    datefmt="%H:%M:%S",
)
log = logging.getLogger("optimize_presets")


# ---------------------------------------------------------------------------
# Detector registry — search spaces and constructor mapping
# ---------------------------------------------------------------------------


@dataclass
class DetectorDef:
    """Definition of a detector and its optimizable parameter space.

    :param name: Human-readable detector name.
    :type name: str
    :param cls_name: Python class name in ``le_lsd`` (double-precision variant).
    :type cls_name: str
    :param params: List of ``(name, type, min, max, step)`` tuples defining
        the search space for each parameter.
    :type params: list[tuple]
    :param color: The detector takes a color image.
    :type color: bool
    :param keep: Keep one detector per image, which filters it only once.
    :type keep: bool
    """

    name: str
    cls_name: str
    params: list[tuple[str, str, Any, Any, Any]] = field(default_factory=list)
    color: bool = False
    keep: bool = False


# Each param tuple: (name, type, min, max, step)
# The ranges are wide enough that the best parameter sets for York Urban do not
# crowd at an end that could be moved.
# type: "float", "int", "bool"
DETECTOR_DEFS: list[DetectorDef] = [
    DetectorDef(
        name="LsdCC",
        cls_name="LsdCC_f64",
        params=[
            ("nms_th_low", "float", 0.002, 0.150, 0.002),
            ("nms_th_high", "float", 0.005, 0.300, 0.005),
            ("edge_min_pixels", "int", 3, 100, 5),
            ("edge_max_gap", "int", 0, 5, 1),
            ("split_error_distance", "float", 0.5, 5.0, 0.5),
        ],
    ),
    DetectorDef(
        name="LsdCP",
        cls_name="LsdCP_f64",
        params=[
            ("nms_th_low", "float", 0.002, 0.150, 0.002),
            ("nms_th_high", "float", 0.005, 0.300, 0.005),
            ("edge_min_pixels", "int", 3, 100, 5),
            ("edge_max_gap", "int", 0, 5, 1),
            ("split_error_distance", "float", 0.5, 5.0, 0.5),
            ("edge_pattern_tolerance", "int", 1, 5, 1),
        ],
    ),
    DetectorDef(
        name="LsdBurns",
        cls_name="LsdBurns_f64",
        params=[
            ("nms_th_low", "float", 0.002, 0.150, 0.002),
            ("nms_th_high", "float", 0.005, 0.300, 0.005),
            ("edge_min_pixels", "int", 3, 150, 5),
            ("edge_partitions", "int", 4, 24, 4),
        ],
    ),
    DetectorDef(
        name="LsdFBW",
        cls_name="LsdFBW_f64",
        params=[
            ("nms_th_low", "float", 0.002, 0.150, 0.002),
            ("nms_th_high", "float", 0.005, 0.300, 0.005),
            ("edge_min_pixels", "int", 3, 200, 5),
            ("angle_th", "float", 10.0, 45.0, 5.0),
        ],
    ),
    DetectorDef(
        name="LsdFGioi",
        cls_name="LsdFGioi_f64",
        params=[
            ("quant_error", "float", 0.5, 10.0, 0.5),
            ("angle_th", "float", 10.0, 60.0, 5.0),
            ("log_eps", "float", -5.0, 80.0, 5.0),
            ("density_th", "float", 0.1, 1.0, 0.1),
            ("bins", "int", 256, 2048, 256),
        ],
    ),
    DetectorDef(
        name="LsdEDLZ",
        cls_name="LsdEDLZ_f64",
        params=[
            ("grad_th", "float", 5.0, 250.0, 5.0),
            ("anchor_th", "float", 1.0, 25.0, 1.0),
            ("scan_int", "int", 1, 4, 1),
            ("min_len", "int", 5, 100, 5),
            ("fit_error", "float", 0.5, 5.0, 0.5),
            ("validate", "bool", 0, 1, 1),
        ],
    ),
    DetectorDef(
        name="LsdEL",
        cls_name="LsdEL_f64",
        params=[
            ("nms_th_low", "float", 0.002, 0.150, 0.002),
            ("nms_th_high", "float", 0.005, 0.300, 0.005),
            ("edge_min_pixels", "int", 3, 200, 5),
            ("split_error_distance", "float", 0.5, 15.0, 0.5),
        ],
    ),
    DetectorDef(
        name="LsdEP",
        cls_name="LsdEP_f64",
        params=[
            ("nms_th_low", "float", 0.002, 0.150, 0.002),
            ("nms_th_high", "float", 0.005, 0.300, 0.005),
            ("edge_min_pixels", "int", 3, 200, 5),
            ("split_error_distance", "float", 0.5, 15.0, 0.5),
        ],
    ),
    DetectorDef(
        name="LsdHoughP",
        cls_name="LsdHoughP_f64",
        params=[
            ("nms_th_low", "float", 0.002, 0.150, 0.002),
            ("nms_th_high", "float", 0.005, 0.500, 0.005),
            ("hough_rho", "float", 0.5, 3.0, 0.5),
            # The votes of a whole line count, so a high threshold loses short
            # edges that no other edge continues.
            ("hough_vote_th", "int", 10, 300, 10),
            ("edge_min_len", "float", 5.0, 60.0, 5.0),
            ("edge_max_gap", "float", 1.0, 15.0, 2.0),
        ],
    ),
]

#: The "LSD EL ..." detectors of the line analyzer: name there after "LSD EL",
#: class in ``el_variants``, and the scale of the edge thresholds. The gradients,
#: quadrature filters and phase congruencies each have a magnitude of their own.
EL_VARIANTS: list[tuple[str, str, float]] = [
    ("QFSt Odd", "QfstOdd", 1.0),
    ("SQ Odd", "SqOdd", 1.0),
    ("SQF Odd", "SqfOdd", 1.0),
    ("SQLGF Odd", "SqlgfOdd", 2.0),
    ("QFSt Even", "QfstEven", 1.0),
    ("SQ Even", "SqEven", 1.0),
    ("SQF Even", "SqfEven", 0.5),
    ("SQLGF Even", "SqlgfEven", 1.0),
    ("PCLG", "Pclg", 2.5),
    ("PCSQ", "Pcsq", 3.0),
    ("PCLSq", "Pclsq", 0.5),
    ("PCLSqf", "Pclsqf", 0.5),
    ("SUSAN", "Susan", 1.5),
    ("RMG", "Rmg", 1.5),
    ("RCMG", "Rcmg", 0.2),
]

DETECTOR_DEFS += [
    DetectorDef(
        name=f"LsdEL {variant}",
        cls_name=cls_name,
        params=[
            ("nms_th_low", "float", 0.002 * scale, 0.150 * scale, 0.002 * scale),
            ("nms_th_high", "float", 0.005 * scale, 0.300 * scale, 0.005 * scale),
            ("edge_min_pixels", "int", 3, 200, 5),
            ("split_error_distance", "float", 0.5, 15.0, 0.5),
        ],
        color=variant == "RCMG",
        keep=True,
    )
    for variant, cls_name, scale in EL_VARIANTS
]

#: The presets and the score each one is chosen by.
PRESET_PROFILES: dict[str, str] = {
    "fast": "precision",
    "balanced": "f1",
    "accurate": "recall",
}

#: Least recall of "fast", as a share of the recall of "balanced".
MIN_RECALL_SHARE = 0.5

#: Least precision of "accurate", as a share of the precision of "balanced".
MIN_PRECISION_SHARE = 0.75

#: How far the second round of samples goes from a chosen one, to each side, as a
#: share of the range of a parameter.
NEAR_SHARE = 0.1


# ---------------------------------------------------------------------------
# Helper functions
# ---------------------------------------------------------------------------


def build_param_ranges(
    detector_def: DetectorDef,
) -> list[Any]:
    """Build a list of ``ParamRange`` objects from a detector definition.

    :param detector_def: Detector definition with parameter specifications.
    :type detector_def: DetectorDef
    :return: List of ParamRange objects for the optimizer.
    :rtype: list[le_algorithm.ParamRange]
    """
    ranges = []
    for name, ptype, min_val, max_val, step in detector_def.params:
        if ptype == "int":
            ranges.append(
                _le_algorithm.ParamRange.make_int(
                    name, int(min_val), int(max_val), int(step)
                )
            )
        elif ptype == "bool":
            ranges.append(_le_algorithm.ParamRange.make_bool(name))
        else:
            ranges.append(
                _le_algorithm.ParamRange(
                    name, float(min_val), float(max_val), float(step)
                )
            )
    return ranges


def _gray_values(image: np.ndarray) -> np.ndarray:
    """Convert a color image to gray, with the values ``load_images`` gives.

    :param image: Grayscale image, or a color image in the order of OpenCV (uint8).
    :type image: numpy.ndarray
    :return: Grayscale image (uint8).
    :rtype: numpy.ndarray
    """
    if image.ndim == 2:
        return image
    return np.array(Image.fromarray(image[..., ::-1]).convert("L"), dtype=np.uint8)


def _compute_gradient_magnitude(gray: np.ndarray) -> np.ndarray:
    """Compute gradient magnitude from a grayscale image using Sobel.

    :param gray: Grayscale input image (uint8).
    :type gray: numpy.ndarray
    :return: Gradient magnitude image (float32).
    :rtype: numpy.ndarray
    """
    cv2 = _ensure_cv2()
    gray_f = gray.astype(np.float32) / 255.0
    gx = cv2.Sobel(gray_f, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(gray_f, cv2.CV_32F, 0, 1, ksize=3)
    return cv2.magnitude(gx, gy)


def make_detect_fn(
    detector_cls: type,
    refine: bool = False,
    keep: bool = False,
) -> Any:
    """Create a detection function for the optimizer.

    Returns a callable matching the signature expected by ``ParamOptimizer``:
    ``(src: np.ndarray, params: list[dict]) -> list[LineSegment_f64]``

    :param detector_cls: The LSD detector class (double-precision variant).
    :type detector_cls: type
    :param refine: Apply precision refinement after detection.
    :type refine: bool
    :param keep: Keep one detector per image. Every call must set the same
        parameters, and the images must stay as they are.
    :type keep: bool
    :return: Detection function suitable for ParamOptimizer.optimize().
    :rtype: callable
    """
    precision_opt = _le_algorithm.PrecisionOptimize() if refine else None
    kept: dict[int, Any] = {}

    def detector_for(src: np.ndarray) -> Any:
        """Make a detector, or take the one that has seen the image."""
        if not keep:
            return detector_cls()
        key = src.ctypes.data
        if key not in kept:
            kept[key] = detector_cls()
        return kept[key]

    def detect_fn(
        src: np.ndarray,
        params: list[dict[str, Any]],
    ) -> list[Any]:
        """Detect line segments with the given parameters.

        :param src: Input image, gray or color as the detector takes it (uint8).
        :type src: np.ndarray
        :param params: Parameter configuration as list of name/value dicts.
        :type params: list[dict[str, Any]]
        :return: Detected line segments.
        :rtype: list[LineSegment_f64]
        """
        det = detector_for(src)
        for p in params:
            name = p["name"]
            value = p["value"]
            if isinstance(value, bool):
                det.set_int(name, int(value))
            elif isinstance(value, int):
                det.set_int(name, value)
            elif isinstance(value, float):
                det.set_float(name, value)
        det.detect(src)
        segments = det.line_segments()

        # Optional precision refinement
        if precision_opt is not None and segments:
            mag = _compute_gradient_magnitude(_gray_values(src))
            _, segments = precision_opt.optimize_all(mag, segments)

        return segments

    return detect_fn


def load_images(
    image_dirs: list[Path],
    gt_image_names: set[str],
    max_images: int = 0,
    color: bool = False,
) -> list[tuple[str, np.ndarray]]:
    """Load images that have corresponding ground truth entries.

    :param image_dirs: Directories to search for images.
    :type image_dirs: list[Path]
    :param gt_image_names: Set of image filenames present in ground truth.
    :type gt_image_names: set[str]
    :param max_images: Maximum number of images to load (0 = all).
    :type max_images: int
    :param color: Load the images as blue, green and red like OpenCV, not as gray.
    :type color: bool
    :return: List of (image_name, image) tuples.
    :rtype: list[tuple[str, np.ndarray]]
    """
    images: list[tuple[str, np.ndarray]] = []
    seen: set[str] = set()

    for image_dir in image_dirs:
        if not image_dir.is_dir():
            log.warning("Image directory not found: %s", image_dir)
            continue
        for img_path in sorted(image_dir.iterdir()):
            if img_path.suffix.lower() not in {".jpg", ".jpeg", ".png", ".bmp"}:
                continue
            name = img_path.name
            if name not in gt_image_names or name in seen:
                continue
            try:
                pil_img = Image.open(img_path).convert("RGB" if color else "L")
                img = np.array(pil_img, dtype=np.uint8)
                if color:
                    img = np.ascontiguousarray(img[..., ::-1])
            except Exception:  # noqa: BLE001
                log.warning("Failed to read image: %s", img_path)
                continue
            images.append((name, img))
            seen.add(name)
            if 0 < max_images <= len(images):
                break
        if 0 < max_images <= len(images):
            break

    return images


def load_ground_truth(
    gt_paths: list[Path],
) -> list[Any]:
    """Load ground truth entries from CSV files.

    :param gt_paths: Paths to ground truth CSV files.
    :type gt_paths: list[Path]
    :return: Combined list of GroundTruthEntry objects.
    :rtype: list[le_algorithm.GroundTruthEntry]
    """
    all_entries: list[Any] = []
    for gt_path in gt_paths:
        if not gt_path.is_file():
            log.warning("Ground truth file not found: %s", gt_path)
            continue
        entries = _le_algorithm.GroundTruthLoader.load_csv(str(gt_path))
        log.debug("Loaded %d ground truth entries from %s", len(entries), gt_path.name)
        all_entries.extend(entries)
    return all_entries


def format_duration(seconds: float) -> str:
    """Format a duration in seconds to a human-readable string.

    :param seconds: Duration in seconds.
    :type seconds: float
    :return: Formatted string like ``"2m 30s"`` or ``"1h 15m"``.
    :rtype: str
    """
    if seconds < 60:
        return f"{seconds:.1f}s"
    minutes = int(seconds // 60)
    secs = int(seconds % 60)
    if minutes < 60:
        return f"{minutes}m {secs}s"
    hours = minutes // 60
    mins = minutes % 60
    return f"{hours}h {mins}m"


def params_to_dict(params: list[dict[str, Any]]) -> dict[str, Any]:
    """Convert a param config list to a simple name→value dict.

    The detectors sort their two edge thresholds, so the smaller one is called
    low here, whichever way they were drawn.

    :param params: Parameter configuration from optimizer results.
    :type params: list[dict[str, Any]]
    :return: Dictionary mapping parameter names to values.
    :rtype: dict[str, Any]
    """
    result: dict[str, Any] = {}
    for p in params:
        val = p["value"]
        # Round floats for cleaner output
        if isinstance(val, float):
            val = round(val, 6)
        result[p["name"]] = val
    if "nms_th_low" in result:
        thresholds = sorted((result["nms_th_low"], result["nms_th_high"]))
        result["nms_th_low"], result["nms_th_high"] = thresholds
    return result


# ---------------------------------------------------------------------------
# Main optimization
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class Sample:
    """A sampled parameter set with its mean scores over the images.

    :param params: Parameter names and values.
    :type params: dict[str, Any]
    :param precision: Mean precision.
    :type precision: float
    :param recall: Mean recall.
    :type recall: float
    :param f1: Mean F1 score.
    :type f1: float
    :param lines: Mean number of detected lines.
    :type lines: float
    """

    params: dict[str, Any]
    precision: float
    recall: float
    f1: float
    lines: float


@dataclass(frozen=True)
class SearchJob:
    """The samples of a detector, to be scored on some of the images.

    :param detector: Detector definition with search space.
    :type detector: DetectorDef
    :param images: List of (name, image) tuples.
    :type images: list[tuple[str, np.ndarray]]
    :param gt_paths: Ground truth CSV files.
    :type gt_paths: list[Path]
    :param num_samples: Number of random parameter sets to try.
    :type num_samples: int
    :param measure: What the scores count, ``"endpoints"`` or ``"coverage"``.
    :type measure: str
    :param match_threshold: Endpoint distance threshold in pixels, for the measure
        ``"endpoints"`` only.
    :type match_threshold: float
    :param seed: Random seed, the same for all jobs of a detector.
    :type seed: int
    :param refine: Apply precision refinement after detection.
    :type refine: bool
    :param report: Log the progress of this job.
    :type report: bool
    """

    detector: DetectorDef
    images: list[tuple[str, np.ndarray]]
    gt_paths: list[Path]
    num_samples: int
    measure: str
    match_threshold: float
    seed: int
    refine: bool
    report: bool


def score_samples(job: SearchJob) -> list[Sample]:
    """Score every sample of a detector on the images of a job.

    :param job: What to score.
    :type job: SearchJob
    :return: One entry per sample, in no particular order.
    :rtype: list[Sample]
    """
    _import_modules()
    name = job.detector.name
    start_time = time.time()
    last_report = [start_time]

    def progress_callback(step: int, total: int, _best_score: float) -> bool:
        """Report the progress every ten seconds.

        :param step: Current step number.
        :type step: int
        :param total: Total number of steps.
        :type total: int
        :return: True to continue.
        :rtype: bool
        """
        now = time.time()
        if job.report and now - last_report[0] >= 10.0:
            eta = (total - step) * (now - start_time) / step
            log.info("  [%s] %d/%d, ETA %s", name, step, total, format_duration(eta))
            last_report[0] = now
        return True

    # Every result holds all three scores, so the metric does not matter here.
    optimizer = _le_algorithm.ParamOptimizer(match_threshold=job.match_threshold)
    optimizer.measure = getattr(_le_algorithm.OptimMeasure, job.measure.upper())
    result = optimizer.optimize(
        _le_algorithm.RandomSearchStrategy(num_samples=job.num_samples, seed=job.seed),
        build_param_ranges(job.detector),
        job.images,
        load_ground_truth(job.gt_paths),
        make_detect_fn(
            _detector_class(job.detector.cls_name),
            refine=job.refine,
            keep=job.detector.keep,
        ),
        progress_callback,
    )
    return [
        Sample(
            params_to_dict(r.params),
            r.accuracy.precision,
            r.accuracy.recall,
            r.accuracy.f1,
            r.mean_detections,
        )
        for r in result.all_results
    ]


def merge_scores(parts: list[tuple[int, list[Sample]]]) -> list[Sample]:
    """Average the scores of the same samples on several groups of images.

    :param parts: Number of images and the scored samples of each group.
    :type parts: list[tuple[int, list[Sample]]]
    :return: One entry per sample with its means over all images, rounded so that
        the grouping does not show, ordered by parameters.
    :rtype: list[Sample]
    """
    total = sum(count for count, _ in parts)
    sums: dict[tuple[tuple[str, Any], ...], np.ndarray] = {}
    for count, samples in parts:
        # parameters that were drawn twice have two entries with the same scores
        once = {tuple(sample.params.items()): sample for sample in samples}
        for key, sample in once.items():
            scores = np.array(
                [sample.precision, sample.recall, sample.f1, sample.lines]
            )
            sums[key] = sums.get(key, 0.0) + scores * count
    return [
        Sample(dict(key), *(round(float(v), 6) for v in sums[key] / total))
        for key in sorted(sums)
    ]


def choose_presets(
    samples: list[Sample],
    min_recall_share: float = MIN_RECALL_SHARE,
    min_precision_share: float = MIN_PRECISION_SHARE,
    max_lines: float = 0,
) -> dict[str, Sample]:
    """Choose the presets of a detector among its scored samples.

    :param samples: The scored samples, at least one.
    :type samples: list[Sample]
    :param min_recall_share: Least recall of "fast", as a share of the recall of
        "balanced".
    :type min_recall_share: float
    :param min_precision_share: Least precision of "accurate", as a share of the
        precision of "balanced".
    :type min_precision_share: float
    :param max_lines: Most lines per image of "fast" and "balanced", 0 for any.
    :type max_lines: float
    :return: The chosen sample per name in :data:`PRESET_PROFILES`.
    :rtype: dict[str, Sample]
    :raises ValueError: If every sample gives more lines than allowed.
    """
    few = [s for s in samples if s.lines <= max_lines] if max_lines else samples
    if not few:
        raise ValueError(f"every sample gives more than {max_lines} lines per image")
    balanced = max(few, key=lambda s: s.f1)
    recall = min_recall_share * balanced.recall
    precision = min_precision_share * balanced.precision
    return {
        "fast": max((s for s in few if s.recall >= recall), key=lambda s: s.precision),
        "balanced": balanced,
        "accurate": max(
            (s for s in samples if s.precision >= precision), key=lambda s: s.recall
        ),
    }


def near(detector: DetectorDef, sample: Sample) -> DetectorDef:
    """Narrow the search space of a detector to the surroundings of a sample.

    :param detector: Detector definition with the whole search space.
    :type detector: DetectorDef
    :param sample: The sample in the middle, except at the ends of a range.
    :type sample: Sample
    :return: The same detector with narrower ranges; switches stay open.
    :rtype: DetectorDef
    """
    params = []
    for name, ptype, low, high, step in detector.params:
        if ptype != "bool":
            reach = NEAR_SHARE * (high - low)
            if ptype == "int":
                reach = max(1, round(reach))
            value = sample.params[name]
            low, high = max(low, value - reach), min(high, value + reach)
        params.append((name, ptype, low, high, step))
    return replace(detector, params=params)


def score_groups(
    pool: Any,
    space: DetectorDef,
    num_samples: int,
    groups: list[Any],
    args: argparse.Namespace,
) -> list[Sample]:
    """Score random samples of a search space on all images.

    :param pool: Processes that share the work.
    :type pool: multiprocessing.pool.Pool
    :param space: Detector definition with search space.
    :type space: DetectorDef
    :param num_samples: Number of random parameter sets to try.
    :type num_samples: int
    :param groups: Images of each process, as lists of (name, image) tuples.
    :type groups: list[list[tuple[str, np.ndarray]]]
    :param args: Parsed command-line arguments.
    :type args: argparse.Namespace
    :return: The scored samples.
    :rtype: list[Sample]
    """
    jobs = [
        SearchJob(
            detector=space,
            images=group,
            gt_paths=[Path(p) for p in args.ground_truth],
            num_samples=num_samples,
            measure=args.measure,
            match_threshold=args.match_threshold,
            seed=args.seed,
            refine=args.refine,
            report=index == 0,
        )
        for index, group in enumerate(groups)
    ]
    parts = pool.map(score_samples, jobs, chunksize=1)
    return merge_scores(list(zip(map(len, groups), parts)))


def search(
    pool: Any, detector: DetectorDef, groups: list[Any], args: argparse.Namespace
) -> list[Sample]:
    """Score random samples of a detector, and as many again near the best ones.

    :param pool: Processes that share the work.
    :type pool: multiprocessing.pool.Pool
    :param detector: Detector definition with search space.
    :type detector: DetectorDef
    :param groups: Images of each process, as lists of (name, image) tuples.
    :type groups: list[list[tuple[str, np.ndarray]]]
    :param args: Parsed command-line arguments.
    :type args: argparse.Namespace
    :return: All scored samples.
    :rtype: list[Sample]
    """
    samples = score_groups(pool, detector, args.samples, groups, args)
    chosen = choose(samples, args)
    for sample in chosen.values():
        samples += score_groups(
            pool, near(detector, sample), -(-args.samples // len(chosen)), groups, args
        )
    return samples


def choose(samples: list[Sample], args: argparse.Namespace) -> dict[str, Sample]:
    """Choose the presets by the limits on the command line.

    :param samples: The scored samples, at least one.
    :type samples: list[Sample]
    :param args: Parsed command-line arguments.
    :type args: argparse.Namespace
    :return: The chosen sample per name in :data:`PRESET_PROFILES`.
    :rtype: dict[str, Sample]
    """
    return choose_presets(
        samples, args.min_recall_share, args.min_precision_share, args.max_lines
    )


def fixed(detector: DetectorDef, params: dict[str, Any]) -> DetectorDef:
    """Narrow the search space of a detector to one parameter set.

    :param detector: Detector definition with the whole search space.
    :type detector: DetectorDef
    :param params: Value of every parameter in the search space.
    :type params: dict[str, Any]
    :return: The same detector with that set as its only sample.
    :rtype: DetectorDef
    """
    # A range of a switch always has both ends, but detectors take 0 and 1 as well.
    # One set gains nothing from kept detectors, which fill the memory on many images.
    return replace(
        detector,
        keep=False,
        params=[
            (name, "float", params[name], params[name], 1.0)
            if ptype == "float"
            else (name, "int", int(params[name]), int(params[name]), 1)
            for name, ptype, *_ in detector.params
        ],
    )


def score_presets(args: argparse.Namespace) -> dict[str, dict[str, Sample]]:
    """Score the presets of a file without a search and print them as a table.

    :param args: Parsed command-line arguments.
    :type args: argparse.Namespace
    :return: Scores per detector and preset.
    :rtype: dict[str, dict[str, Sample]]
    """
    _import_modules()
    with open(args.score, encoding="utf-8") as f:
        presets = json.load(f)["detectors"]
    names = {
        e.image_name for e in load_ground_truth([Path(p) for p in args.ground_truth])
    }
    image_dirs = [Path(d) for d in args.image_dir]
    scores: dict[str, dict[str, Sample]] = {}
    print(f"| {'Detector':<16} | {'Preset':<8} |     P |     R |    F1 | lines/img |")
    print(f"|:{'-' * 16}-|:{'-' * 8}-|------:|------:|------:|----------:|")
    groups: dict[bool, list[Any]] = {}
    with multiprocessing.Pool(args.jobs) as pool:
        for detector in DETECTOR_DEFS:
            if detector.name not in (args.detectors or presets):
                continue
            if detector.color not in groups:
                images = load_images(
                    image_dirs, names, args.max_images, color=detector.color
                )
                jobs = min(args.jobs, len(images))
                groups[detector.color] = [images[i::jobs] for i in range(jobs)]
            scores[detector.name] = {}
            for preset in PRESET_PROFILES:
                (sample,) = score_groups(
                    pool,
                    fixed(detector, presets[detector.name][preset]["params"]),
                    1,
                    groups[detector.color],
                    args,
                )
                scores[detector.name][preset] = sample
                print(
                    f"| {detector.name:<16} | {preset:<8} | {sample.precision:.3f}"
                    f" | {sample.recall:.3f} | {sample.f1:.3f} | {sample.lines:9.0f} |",
                    flush=True,
                )
    return scores


def run_optimization(args: argparse.Namespace) -> dict[str, Any]:
    """Run the full optimization pipeline.

    :param args: Parsed command-line arguments.
    :type args: argparse.Namespace
    :return: Complete results dictionary ready for JSON serialization.
    :rtype: dict[str, Any]
    """
    _import_modules()

    # The search takes 0 as "any seed" and would draw one in every process, but
    # all processes must score the same samples.
    args.seed = args.seed or secrets.randbelow(2**31 - 1) + 1

    # Load ground truth
    gt_paths = [Path(p) for p in args.ground_truth]
    ground_truth = load_ground_truth(gt_paths)
    if not ground_truth:
        log.error("No ground truth data loaded. Aborting.")
        sys.exit(1)

    gt_image_names = {entry.image_name for entry in ground_truth}
    log.info(
        "Ground truth: %d entries across %d images",
        sum(len(entry.segments) for entry in ground_truth),
        len(gt_image_names),
    )

    # Load images
    image_dirs = [Path(d) for d in args.image_dir]
    images = load_images(image_dirs, gt_image_names, max_images=args.max_images)
    if not images:
        log.error("No images loaded. Check --image-dir paths.")
        sys.exit(1)
    log.info("Loaded %d images with ground truth", len(images))

    # Select detectors
    if args.detectors:
        detector_names = set(args.detectors)
        defs = [d for d in DETECTOR_DEFS if d.name in detector_names]
        missing = detector_names - {d.name for d in defs}
        if missing:
            log.error("Unknown detectors: %s", ", ".join(sorted(missing)))
            log.error("Available: %s", ", ".join(d.name for d in DETECTOR_DEFS))
            sys.exit(1)
    else:
        defs = DETECTOR_DEFS

    # Run optimization
    results: dict[str, Any] = {
        "metadata": {
            "ground_truth_files": [str(p) for p in gt_paths],
            "num_images": len(images),
            "num_gt_segments": sum(len(e.segments) for e in ground_truth),
            "num_samples": args.samples,
            "measure": args.measure,
            "seed": args.seed,
            "max_lines": args.max_lines,
            "min_recall_share": args.min_recall_share,
            "min_precision_share": args.min_precision_share,
            "refine": args.refine,
        },
        "detectors": {},
    }

    if args.measure == "endpoints":
        results["metadata"]["match_threshold"] = args.match_threshold

    total_start = time.time()
    jobs = min(args.jobs, len(images))
    # Interleaved, so that every group gets images of all datasets.
    groups = [images[i::jobs] for i in range(jobs)]
    color_groups = groups
    if any(d.color for d in defs):
        images = load_images(image_dirs, gt_image_names, args.max_images, color=True)
        color_groups = [images[i::jobs] for i in range(jobs)]

    with multiprocessing.Pool(jobs) as pool:
        for number, det_def in enumerate(defs, start=1):
            log.info(
                "[%d/%d] %s: %d samples of %d parameters",
                number,
                len(defs),
                det_def.name,
                args.samples,
                len(det_def.params),
            )
            start = time.time()
            samples = search(
                pool, det_def, color_groups if det_def.color else groups, args
            )
            elapsed = round(time.time() - start, 1)
            log.info("  [%s] complete in %s", det_def.name, format_duration(elapsed))
            results["detectors"][det_def.name] = {
                preset: {
                    "params": sample.params,
                    "score": getattr(sample, PRESET_PROFILES[preset]),
                    "precision": sample.precision,
                    "recall": sample.recall,
                    "f1": sample.f1,
                    "lines_per_image": sample.lines,
                    "configs_evaluated": len(samples),
                    "duration_seconds": elapsed,
                }
                for preset, sample in choose(samples, args).items()
            }

    total_elapsed = time.time() - total_start
    results["metadata"]["total_duration_seconds"] = round(total_elapsed, 1)
    log.info("=" * 60)
    log.info("All optimizations complete in %s", format_duration(total_elapsed))
    log.info("=" * 60)

    return results


def print_summary(results: dict[str, Any]) -> None:
    """Print a human-readable summary of optimization results.

    :param results: Results dictionary from run_optimization.
    :type results: dict[str, Any]
    """
    print("\n" + "=" * 72)
    print("PARAMETER PRESET SUMMARY")
    print("=" * 72)

    for det_name, det_results in results["detectors"].items():
        print(f"\n{det_name}:")
        for profile_name, profile_data in det_results.items():
            params = profile_data["params"]
            param_str = ", ".join(f"{k}={v}" for k, v in params.items())
            print(
                f"  {profile_name:>10}: P={profile_data['precision']:.4f}"
                f" R={profile_data['recall']:.4f} F1={profile_data['f1']:.4f}"
                f"  {param_str}"
            )

    meta = results["metadata"]
    print(f"\nTotal time: {format_duration(meta['total_duration_seconds'])}")
    print(f"Images: {meta['num_images']}, GT segments: {meta['num_gt_segments']}")
    print(f"Samples per run: {meta['num_samples']}")


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def main() -> None:
    """Entry point for the preset optimization script."""
    parser = argparse.ArgumentParser(
        description="Optimize LSD detector parameters to generate presets.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    parser.add_argument(
        "--ground-truth",
        required=True,
        nargs="+",
        help="Path(s) to ground truth CSV file(s)",
    )
    parser.add_argument(
        "--image-dir",
        required=True,
        nargs="+",
        help="Path(s) to image directories",
    )
    parser.add_argument(
        "--detectors",
        nargs="*",
        default=None,
        help="Detector names to optimize (default: all). "
        f"Available: {', '.join(d.name for d in DETECTOR_DEFS)}",
    )
    parser.add_argument(
        "--samples",
        type=int,
        default=300,
        help="Number of random parameter samples per detector, and of those near "
        "the best ones (default: 300)",
    )
    parser.add_argument(
        "--max-images",
        type=int,
        default=0,
        help="Maximum number of images to use (0 = all, default: 0)",
    )
    parser.add_argument(
        "--measure",
        choices=["endpoints", "coverage"],
        default="endpoints",
        help="What precision and recall count: whole segments by their endpoints, "
        "or the shared length, for ground truth that marks every line "
        "(default: endpoints)",
    )
    parser.add_argument(
        "--match-threshold",
        type=float,
        default=5.0,
        help="Endpoint distance threshold in pixels, for --measure endpoints "
        "(default: 5.0)",
    )
    parser.add_argument(
        "--max-lines",
        type=float,
        default=0,
        help='Most lines per image that "fast" and "balanced" may give on average, '
        "0 for any (default: 0)",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=42,
        help="Random seed for reproducibility, 0 for any (default: 42)",
    )
    parser.add_argument(
        "--min-recall-share",
        type=float,
        default=MIN_RECALL_SHARE,
        help='Least recall of the "fast" preset, as a share of the recall of '
        f'"balanced" (default: {MIN_RECALL_SHARE})',
    )
    parser.add_argument(
        "--min-precision-share",
        type=float,
        default=MIN_PRECISION_SHARE,
        help='Least precision of the "accurate" preset, as a share of the precision '
        f'of "balanced" (default: {MIN_PRECISION_SHARE})',
    )
    parser.add_argument(
        "--jobs",
        type=int,
        default=1,
        help="Number of processes, which share the images (default: 1)",
    )
    parser.add_argument(
        "--output",
        type=str,
        default="lsd_presets.json",
        help="Output JSON file path (default: lsd_presets.json)",
    )
    parser.add_argument(
        "--score",
        type=str,
        metavar="PRESETS",
        help="Do not search, but score the presets of this JSON file and print them",
    )
    parser.add_argument(
        "--refine",
        action="store_true",
        help="Apply precision refinement (PrecisionOptimize) to detected "
        "segments during optimization. May improve accuracy at the cost "
        "of slower evaluation.",
    )
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="Enable verbose logging",
    )

    args = parser.parse_args()
    if args.samples < 1 or args.jobs < 1:
        parser.error("--samples and --jobs must be 1 or more")
    if not 0 <= args.min_recall_share <= 1:
        parser.error("--min-recall-share must be between 0 and 1")
    if not 0 <= args.min_precision_share <= 1:
        parser.error("--min-precision-share must be between 0 and 1")
    if args.max_lines < 0:
        parser.error("--max-lines must be 0 or more")

    if args.verbose:
        log.setLevel(logging.DEBUG)

    if args.score:
        score_presets(args)
        return

    # Print available detectors if none specified
    log.info("Available detectors: %s", ", ".join(d.name for d in DETECTOR_DEFS))
    if args.detectors:
        log.info("Selected detectors: %s", ", ".join(args.detectors))

    # Run optimization
    results = run_optimization(args)

    # Write output
    output_path = Path(args.output)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with open(output_path, "w", encoding="utf-8") as f:
        json.dump(results, f, indent=2, ensure_ascii=False)
    log.info("Results written to %s", output_path)

    # Print summary
    print_summary(results)


if __name__ == "__main__":
    main()
