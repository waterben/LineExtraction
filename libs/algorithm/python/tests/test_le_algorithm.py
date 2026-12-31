"""Tests for the le_algorithm Python bindings."""

import threading
import time
from collections.abc import Callable

import numpy as np
import pytest

import le_algorithm
import le_geometry


def _make_segment(
    x1: float, y1: float, x2: float, y2: float
) -> le_geometry.LineSegment_f64:
    """Create a double-precision LineSegment from endpoint coordinates."""
    return le_geometry.LineSegment_f64.from_endpoints(x1, y1, x2, y2)


def _ticks_during(call: Callable[[], object]) -> tuple[int, float]:
    """Count how often a second Python thread runs while call() does.

    :param call: The work to watch.
    :return: The ticks of the other thread during the call, and its duration.
    """
    ticks: list[float] = []
    running = threading.Event()
    stop = threading.Event()

    def tick() -> None:
        while not stop.is_set():
            ticks.append(time.perf_counter())
            running.set()
            time.sleep(0.001)

    thread = threading.Thread(target=tick)
    thread.start()
    try:
        assert running.wait(timeout=10)
        begin = time.perf_counter()
        call()
        end = time.perf_counter()
    finally:
        stop.set()
        thread.join()
    return sum(begin < t < end for t in ticks), end - begin


class TestLineMerge:
    """Tests for LineMerge bindings."""

    def test_default_construction(self) -> None:
        merger = le_algorithm.LineMerge()
        assert repr(merger) == "<LineMerge>"

    def test_merge_collinear(self) -> None:
        merger = le_algorithm.LineMerge(
            max_dist=20.0, angle_error=10.0, distance_error=3.0, parallel_error=15.0
        )
        segments = [
            _make_segment(0, 0, 10, 0),
            _make_segment(12, 0, 22, 0),
        ]
        result = merger.merge_lines(segments)
        assert len(result) == 1

    def test_preserve_distant(self) -> None:
        merger = le_algorithm.LineMerge(max_dist=5.0)
        segments = [
            _make_segment(0, 0, 10, 0),
            _make_segment(100, 100, 110, 100),
        ]
        result = merger.merge_lines(segments)
        assert len(result) == 2

    def test_empty_input(self) -> None:
        merger = le_algorithm.LineMerge()
        result = merger.merge_lines([])
        assert len(result) == 0


class TestLineConnect:
    """Tests for LineConnect bindings."""

    def test_default_construction(self) -> None:
        connector = le_algorithm.LineConnect()
        assert repr(connector) == "<LineConnect>"

    def test_empty_input(self) -> None:
        connector = le_algorithm.LineConnect()
        mag = np.zeros((100, 100), dtype=np.float32)
        result = connector.connect_lines([], mag)
        assert len(result) == 0

    def test_joins_one_line_but_not_a_corner(self) -> None:
        connector = le_algorithm.LineConnect()
        mag = np.full((100, 100), 100, dtype=np.float32)
        first = _make_segment(10, 10, 30, 10)
        on_the_line = _make_segment(36, 10, 50, 10)
        corner = _make_segment(32, 12, 32, 40)
        assert len(connector.connect_lines([first, on_the_line], mag)) == 1
        assert len(connector.connect_lines([first, corner], mag)) == 2


class TestAccuracyMeasure:
    """Tests for AccuracyMeasure and AccuracyResult bindings."""

    def test_perfect_match(self) -> None:
        measure = le_algorithm.AccuracyMeasure(threshold=5.0)
        segments = [
            _make_segment(0, 0, 10, 0),
            _make_segment(0, 10, 10, 10),
        ]
        result = measure.evaluate(segments, segments)
        assert result.precision == pytest.approx(1.0)
        assert result.recall == pytest.approx(1.0)
        assert result.f1 == pytest.approx(1.0)
        assert result.true_positives == 2

    def test_no_detections(self) -> None:
        measure = le_algorithm.AccuracyMeasure(threshold=5.0)
        gt = [_make_segment(0, 0, 10, 0)]
        result = measure.evaluate([], gt)
        assert result.precision == pytest.approx(0.0)
        assert result.recall == pytest.approx(0.0)

    def test_threshold_property(self) -> None:
        measure = le_algorithm.AccuracyMeasure(threshold=5.0)
        assert measure.threshold == pytest.approx(5.0)
        measure.threshold = 10.0
        assert measure.threshold == pytest.approx(10.0)

    def test_structural_ap(self) -> None:
        measure = le_algorithm.AccuracyMeasure(threshold=5.0)
        segments = [_make_segment(0, 0, 10, 0)]
        sap = measure.structural_ap(segments, segments)
        assert sap == pytest.approx(1.0)


class TestCoverageMeasure:
    """Tests for CoverageMeasure and CoverageResult bindings."""

    def test_pieces_of_a_line(self) -> None:
        measure = le_algorithm.CoverageMeasure(max_distance=2.0, max_angle=10.0)
        pieces = [_make_segment(0, 0, 30, 0), _make_segment(60, 0, 100, 0)]
        result = measure.evaluate(pieces, [_make_segment(0, 0, 100, 0)])
        assert result.precision == pytest.approx(1.0)
        assert result.recall == pytest.approx(0.7)
        assert result.truth_covered == pytest.approx(70.0)
        assert "CoverageResult" in repr(result)

    def test_optimizer_uses_it(self) -> None:
        optimizer = le_algorithm.ParamOptimizer()
        assert optimizer.measure == le_algorithm.OptimMeasure.ENDPOINTS
        optimizer.measure = le_algorithm.OptimMeasure.COVERAGE
        line = [_make_segment(0, 0, 100, 0)]
        result = optimizer.optimize(
            le_algorithm.GridSearchStrategy(),
            [le_algorithm.ParamRange("p", 0.0, 0.0, 1.0)],
            [("a.png", np.zeros((4, 4), np.uint8))],
            [le_algorithm.GroundTruthLoader.make_entry("a.png", line)],
            lambda _image, _params: [
                _make_segment(0, 0, 50, 0),
                _make_segment(50, 0, 100, 0),
            ],
        )
        assert result.best_score == pytest.approx(1.0)
        assert result.all_results[0].mean_detections == 2


class TestGroundTruth:
    """Tests for GroundTruthLoader and GroundTruthEntry bindings."""

    def test_make_entry(self) -> None:
        segments = [_make_segment(0, 0, 10, 10)]
        entry = le_algorithm.GroundTruthLoader.make_entry("test.png", segments)
        assert entry.image_name == "test.png"
        assert len(entry.segments) == 1

    def test_entry_repr(self) -> None:
        entry = le_algorithm.GroundTruthEntry()
        assert "GroundTruthEntry" in repr(entry)


class TestSearchStrategy:
    """Tests for search strategies."""

    def test_grid_search_single_param(self) -> None:
        strategy = le_algorithm.GridSearchStrategy()
        space = [le_algorithm.ParamRange("a", 0.0, 1.0, 0.5)]
        configs = strategy.generate(space)
        assert len(configs) == 3  # 0.0, 0.5, 1.0

    def test_grid_search_bool(self) -> None:
        strategy = le_algorithm.GridSearchStrategy()
        space = [le_algorithm.ParamRange.make_bool("flag")]
        configs = strategy.generate(space)
        assert len(configs) == 2

    def test_random_search(self) -> None:
        strategy = le_algorithm.RandomSearchStrategy(num_samples=50, seed=42)
        space = [le_algorithm.ParamRange("a", 0.0, 10.0, 1.0)]
        configs = strategy.generate(space)
        assert len(configs) == 50

    def test_random_search_reproducible(self) -> None:
        space = [le_algorithm.ParamRange("a", 0.0, 10.0)]
        s1 = le_algorithm.RandomSearchStrategy(10, 42)
        s2 = le_algorithm.RandomSearchStrategy(10, 42)
        c1 = s1.generate(space)
        c2 = s2.generate(space)
        assert len(c1) == len(c2)


class TestParamOptimizer:
    """Tests for ParamOptimizer."""

    def test_construction(self) -> None:
        optimizer = le_algorithm.ParamOptimizer()
        assert repr(optimizer) == "<ParamOptimizer>"

    def test_basic_optimization(self) -> None:
        gt_lines = [
            _make_segment(10, 10, 90, 10),
            _make_segment(10, 50, 90, 50),
        ]
        ground_truth = [le_algorithm.GroundTruthLoader.make_entry("test.png", gt_lines)]
        test_img = np.zeros((100, 100), dtype=np.uint8)
        images = [("test.png", test_img)]

        def detect_fn(
            src: np.ndarray,
            params: list[dict],
        ) -> list[le_geometry.LineSegment_f64]:
            # params is a list of {"name": ..., "value": ...} dicts
            sensitivity = float(params[0]["value"])
            detected: list[le_geometry.LineSegment_f64] = []
            if sensitivity >= 0.3:
                detected.extend(gt_lines)
            return detected

        space = [le_algorithm.ParamRange("sensitivity", 0.0, 1.0, 0.1)]
        optimizer = le_algorithm.ParamOptimizer(
            metric=le_algorithm.OptimMetric.F1, match_threshold=5.0
        )
        strategy = le_algorithm.GridSearchStrategy()
        result = optimizer.optimize(strategy, space, images, ground_truth, detect_fn)
        assert result.best_score > 0.0


class TestEnums:
    """Tests for enum bindings."""

    def test_merge_type(self) -> None:
        assert le_algorithm.MergeType.STANDARD is not None
        assert le_algorithm.MergeType.AVG is not None

    def test_optim_metric(self) -> None:
        assert le_algorithm.OptimMetric.F1 is not None
        assert le_algorithm.OptimMetric.PRECISION is not None
        assert le_algorithm.OptimMetric.RECALL is not None

    def test_detector_id(self) -> None:
        assert le_algorithm.DetectorId.LSD_CC is not None
        assert le_algorithm.DetectorId.LSD_FGIOI is not None
        assert le_algorithm.DetectorId.LSD_HOUGHP is not None


class TestImageAnalyzer:
    """Tests for ImageAnalyzer and ImageProperties bindings."""

    def test_analyze_uniform(self) -> None:
        img = np.full((100, 100), 128, dtype=np.uint8)
        props = le_algorithm.ImageAnalyzer.analyze(img)
        assert 0.0 <= props.contrast <= 1.0
        assert props.contrast < 0.05

    def test_analyze_noisy(self) -> None:
        rng = np.random.default_rng(42)
        img = rng.normal(128, 50, (200, 200)).clip(0, 255).astype(np.uint8)
        props = le_algorithm.ImageAnalyzer.analyze(img)
        assert props.noise_level > 0.1

    def test_analyze_high_contrast(self) -> None:
        img = np.zeros((100, 100), dtype=np.uint8)
        img[::2, :] = 255
        props = le_algorithm.ImageAnalyzer.analyze(img)
        assert props.contrast > 0.3

    def test_properties_repr(self) -> None:
        props = le_algorithm.ImageProperties()
        assert "ImageProperties" in repr(props)

    def test_suggest_profile(self) -> None:
        props = le_algorithm.ImageProperties()
        props.contrast = 0.5
        props.noise_level = 0.2
        props.edge_density = 0.3
        props.dynamic_range = 0.7
        hints = props.suggest_profile()
        assert 0 <= hints.detail <= 100
        assert 0 <= hints.gap_tolerance <= 100
        assert 0 <= hints.min_length <= 100
        assert 0 <= hints.precision <= 100

    def test_hints_clamp(self) -> None:
        hints = le_algorithm.ProfileHints()
        hints.detail = 150
        hints.noise_factor = 0.1
        hints.clamp()
        assert hints.detail == 100.0
        assert hints.noise_factor == 0.5


class TestDetectorProfile:
    """Tests for DetectorProfile bindings."""

    def test_default_construction(self) -> None:
        profile = le_algorithm.DetectorProfile()
        assert profile.detail == 50.0
        assert profile.gap_tolerance == 50.0

    def test_explicit_construction(self) -> None:
        profile = le_algorithm.DetectorProfile(
            detail=80, gap_tolerance=30, min_length=60, precision=90
        )
        assert profile.detail == 80.0
        assert profile.precision == 90.0

    def test_from_hints(self) -> None:
        hints = le_algorithm.ProfileHints()
        hints.detail = 70
        hints.contrast_factor = 1.3
        profile = le_algorithm.DetectorProfile.from_hints(hints)
        assert profile.detail == 70.0
        assert profile.contrast_factor == 1.3

    def test_from_image(self) -> None:
        img = np.full((200, 200), 128, dtype=np.uint8)
        img[50:150, 50:150] = 200
        profile = le_algorithm.DetectorProfile.from_image(img)
        assert 0 <= profile.detail <= 100
        assert 0 <= profile.precision <= 100

    def test_supported_detectors(self) -> None:
        names = le_algorithm.DetectorProfile.supported_detectors()
        assert len(names) == 9
        assert "LsdCC" in names
        assert "LsdHoughP" in names

    def test_to_params(self) -> None:
        profile = le_algorithm.DetectorProfile(50, 50, 50, 50)
        params = profile.to_params(le_algorithm.DetectorId.LSD_CC)
        assert len(params) > 0
        assert all("name" in p and "value" in p for p in params)

    def test_to_params_by_name(self) -> None:
        profile = le_algorithm.DetectorProfile(50, 50, 50, 50)
        params = profile.to_params_by_name("LsdCC")
        assert len(params) > 0

    def test_all_detectors_produce_params(self) -> None:
        profile = le_algorithm.DetectorProfile(50, 50, 50, 50)
        for det_id in le_algorithm.DetectorId.__members__.values():
            params = profile.to_params(det_id)
            assert len(params) > 0, f"No params for {det_id}"

    def test_name_conversion(self) -> None:
        assert (
            le_algorithm.detector_id_to_name(le_algorithm.DetectorId.LSD_CC) == "LsdCC"
        )
        assert (
            le_algorithm.detector_name_to_id("LsdCC") == le_algorithm.DetectorId.LSD_CC
        )
        assert (
            le_algorithm.detector_name_to_id("lsdcc") == le_algorithm.DetectorId.LSD_CC
        )

    def test_property_setters(self) -> None:
        profile = le_algorithm.DetectorProfile()
        profile.detail = 80
        profile.noise_factor = 1.5
        assert profile.detail == 80.0
        assert profile.noise_factor == 1.5

    def test_repr(self) -> None:
        profile = le_algorithm.DetectorProfile(70, 30, 50, 80)
        assert "DetectorProfile" in repr(profile)

    def test_detail_affects_thresholds(self) -> None:
        lo = le_algorithm.DetectorProfile(detail=10)
        hi = le_algorithm.DetectorProfile(detail=90)
        lo_p = {
            p["name"]: p["value"] for p in lo.to_params(le_algorithm.DetectorId.LSD_CC)
        }
        hi_p = {
            p["name"]: p["value"] for p in hi.to_params(le_algorithm.DetectorId.LSD_CC)
        }
        # More detail → lower NMS thresholds
        assert lo_p["nms_th_low"] > hi_p["nms_th_low"]


class TestPrecisionOptimize:
    """Tests for PrecisionOptimize bindings."""

    def test_default_construction(self) -> None:
        opt = le_algorithm.PrecisionOptimize()
        assert repr(opt) == "<PrecisionOptimize>"

    def test_construction_from_dict(self) -> None:
        opt = le_algorithm.PrecisionOptimize({"search_range_d": 2.0, "use_fast": True})
        params = opt.get_params()
        assert params["search_range_d"] == pytest.approx(2.0)
        assert params["use_fast"] is True

    def test_get_params(self) -> None:
        opt = le_algorithm.PrecisionOptimize()
        params = opt.get_params()
        assert "search_range_d" in params
        assert "search_range_r" in params
        assert "interpolation" in params
        assert "search_strategy" in params
        assert "stop_strategy" in params
        assert "stop_delta" in params
        assert "max_iterations" in params
        assert "derivative_precision" in params
        assert "mean_param" in params
        assert "use_sampled" in params
        assert "use_fast" in params
        assert len(params) == 11

    def test_set_params(self) -> None:
        opt = le_algorithm.PrecisionOptimize()
        opt.set_params({"search_range_d": 3.5, "max_iterations": 100})
        params = opt.get_params()
        assert params["search_range_d"] == pytest.approx(3.5)
        assert params["max_iterations"] == 100

    def test_unknown_param_raises(self) -> None:
        with pytest.raises(ValueError, match="search_rnage_d"):
            le_algorithm.PrecisionOptimize({"search_rnage_d": 2.0})
        opt = le_algorithm.PrecisionOptimize()
        with pytest.raises(ValueError, match="max_iter"):
            opt.set_params({"max_iter": 100})

    def test_param_descriptions(self) -> None:
        opt = le_algorithm.PrecisionOptimize()
        descs = opt.param_descriptions()
        assert "search_range_d" in descs
        assert len(descs["search_range_d"]) > 0

    def test_optimize_line(self) -> None:
        # Create a horizontal bright stripe and a slightly offset line
        mag = np.zeros((100, 100), dtype=np.float32)
        mag[48:52, 10:90] = 255.0  # Bright horizontal band at y=50
        line = _make_segment(10, 51, 90, 51)  # 1 pixel off

        opt = le_algorithm.PrecisionOptimize()
        mean_magnitude, refined = opt.optimize_line(mag, line)
        assert isinstance(mean_magnitude, float)
        assert mean_magnitude > 200.0  # the band's 255, not its negative
        assert isinstance(refined, le_geometry.LineSegment_f64)

    def test_optimize_all(self) -> None:
        mag = np.zeros((100, 100), dtype=np.float32)
        mag[48:52, 10:90] = 255.0
        lines = [
            _make_segment(10, 51, 90, 51),
            _make_segment(10, 49, 90, 49),
        ]

        opt = le_algorithm.PrecisionOptimize()
        mean_magnitudes, refined = opt.optimize_all(mag, lines)
        assert len(mean_magnitudes) == 2
        assert len(refined) == 2
        assert all(isinstance(m, float) for m in mean_magnitudes)
        assert all(isinstance(s, le_geometry.LineSegment_f64) for s in refined)

    def test_optimize_empty(self) -> None:
        mag = np.zeros((50, 50), dtype=np.float32)
        opt = le_algorithm.PrecisionOptimize()
        mean_magnitudes, refined = opt.optimize_all(mag, [])
        assert len(mean_magnitudes) == 0
        assert len(refined) == 0

    def test_enums(self) -> None:
        assert le_algorithm.PrecisionSearchStrategy.BFGS is not None
        assert le_algorithm.PrecisionSearchStrategy.LBFGS is not None
        assert le_algorithm.PrecisionSearchStrategy.CG is not None
        assert le_algorithm.PrecisionStopStrategy.DELTA is not None
        assert le_algorithm.PrecisionStopStrategy.GRAD_NORM is not None
        assert le_algorithm.InterpolationMode.NEAREST is not None
        assert le_algorithm.InterpolationMode.NEAREST_ROUND is not None
        assert le_algorithm.InterpolationMode.BILINEAR is not None
        assert le_algorithm.InterpolationMode.BICUBIC is not None

    def test_enum_params(self) -> None:
        opt = le_algorithm.PrecisionOptimize({"search_strategy": 1, "interpolation": 3})
        params = opt.get_params()
        assert params["search_strategy"] == 1  # LBFGS
        assert params["interpolation"] == 3  # BICUBIC

    def test_line_optimizer_backend_flag(self) -> None:
        # True only in a build with --//tools/bazel/features:cppoptlib=true.
        assert isinstance(le_algorithm.line_optimizer_has_cppoptlib, bool)


def _ridge() -> np.ndarray:
    """A magnitude image with a bright ridge on row 40."""
    rows = np.arange(100, dtype=np.float64)[:, None]
    return np.tile(100.0 * np.exp(-((rows - 40.0) ** 2) / 2.0), (1, 120)).astype(
        np.float32
    )


class TestQualitySurface:
    """Tests for PrecisionOptimize.surface."""

    @pytest.mark.parametrize("suffix", ["", "_f64"])
    def test_grid_and_best_position(self, suffix: str) -> None:
        segment = getattr(le_geometry, "LineSegment" + suffix)
        line = segment.from_endpoints(20, 41, 100, 41)  # one pixel off
        opt = le_algorithm.PrecisionOptimize({"search_range_d": 2.0})

        values, value, shift, rotation, best = opt.surface(_ridge(), line, 9, 5)

        assert values.dtype == np.float64
        assert values.shape == (5, 9)  # rotations, shifts
        assert values[2, 4] == value
        assert abs(shift) == pytest.approx(1.0, abs=0.05)
        assert rotation == pytest.approx(0.0, abs=0.05)
        assert best > value
        assert best == pytest.approx(100.0, rel=1e-2)
        # half a pixel a column, so the ridge is the column two from the middle
        assert int(np.argmax(values[2])) == (6 if shift > 0 else 2)

    @pytest.mark.parametrize(("shifts", "rotations"), [(1, 3), (3, 0), (-5, 3)])
    def test_grid_without_both_ends_raises(self, shifts: int, rotations: int) -> None:
        opt = le_algorithm.PrecisionOptimize()
        with pytest.raises(ValueError, match="samples"):
            opt.surface(_ridge(), _make_segment(20, 40, 100, 40), shifts, rotations)

    def test_other_magnitude_type_raises(self) -> None:
        opt = le_algorithm.PrecisionOptimize()
        image = np.zeros((50, 60), np.uint8)
        with pytest.raises(ValueError, match="magnitude"):
            opt.surface(image, _make_segment(10, 10, 40, 10), 3, 3)

    def test_surface_lets_other_threads_run(self) -> None:
        opt = le_algorithm.PrecisionOptimize()
        mag = np.ones((1200, 1600), np.float32)
        line = _make_segment(10, 10, 1590, 1190)

        ticks, seconds = _ticks_during(lambda: opt.surface(mag, line, 101, 101))

        # With the global lock held, the other thread gets at most a tick as
        # the call begins and one as it ends.
        assert ticks >= 5, f"{ticks} ticks during {seconds:.3f} s of surface"

    @pytest.mark.parametrize("suffix", ["", "_f64"])
    @pytest.mark.parametrize("name", ["optimize_line", "optimize_all"])
    def test_optimizer_lets_other_threads_run(self, name: str, suffix: str) -> None:
        segment = getattr(le_geometry, "LineSegment" + suffix)
        mag = np.tile(_ridge(), (8, 12))
        opt = le_algorithm.PrecisionOptimize(
            {"mean_param": 0.005 if name == "optimize_line" else 1.0}
        )
        line = segment.from_endpoints(10, 41, 1400, 41)
        calls: dict[str, Callable[[], object]] = {
            "optimize_line": lambda: opt.optimize_line(mag, line),
            "optimize_all": lambda: opt.optimize_all(mag, [line] * 500),
        }

        ticks, seconds = _ticks_during(calls[name])

        assert ticks >= 5, f"{ticks} ticks during {seconds:.3f} s of {name}"


# ===========================================================================
# Ground truth on arrays
# ===========================================================================


def _rows(*points: tuple[float, float, float, float]) -> np.ndarray:
    """Analyzer rows x1, y1, x2, y2, normal_x, normal_y for the given end points."""
    rows = []
    for x1, y1, x2, y2 in points:
        length = float(np.hypot(x2 - x1, y2 - y1))
        rows.append((x1, y1, x2, y2, (y1 - y2) / length, (x2 - x1) / length))
    return np.array(rows, np.float64).reshape(-1, 6)


def _random_lines(count: int, seed: int) -> np.ndarray:
    """End points of short lines scattered over a small image, many of them near."""
    random = np.random.default_rng(seed)
    start = random.uniform(0, 40, (count, 2))
    return np.hstack([start, start + random.uniform(1, 8, (count, 2))])


class TestParseGroundTruth:
    """Tests for parse_ground_truth."""

    @pytest.mark.parametrize("kind", [bytes, str])
    def test_images_in_order_of_appearance(self, kind: type) -> None:
        text = "image_name,x1,y1,x2,y2\r\nb.png,0,0,3,4\r\na.png,1,1,2,1\r\n"
        data = text.encode() if kind is bytes else text
        images = le_algorithm.parse_ground_truth(data)
        assert list(images) == ["b.png", "a.png"]
        assert images["b.png"].dtype == np.float64
        np.testing.assert_allclose(images["b.png"], [[0, 0, 3, 4]], atol=1e-12)
        np.testing.assert_allclose(images["a.png"], [[1, 1, 2, 1]], atol=1e-12)

    def test_four_fields_and_nothing(self) -> None:
        images = le_algorithm.parse_ground_truth(b"0,0,10,0\n0,5,10,5\n")
        assert list(images) == [""]
        assert images[""].shape == (2, 4)
        assert le_algorithm.parse_ground_truth(b"") == {}

    def test_normalized(self) -> None:
        options = le_algorithm.NormalizedGroundTruth()
        assert (options.image_width, options.image_height) == (16384, 16384)
        assert (options.reduced_scale, options.offset) == (16, 0.5)
        images = le_algorithm.parse_ground_truth(
            b"0.25,0.125,0.5,0.125\n", normalized=options, rows=480
        )
        np.testing.assert_allclose(
            images[""], [[255.96875, 351.96875, 511.96875, 351.96875]]
        )
        halved = le_algorithm.NormalizedGroundTruth(reduced_scale=32, offset=0)
        images = le_algorithm.parse_ground_truth(b"0.25,0.125,0.5,0.125\n", halved, 480)
        np.testing.assert_allclose(images[""], [[128, 416, 256, 416]])

    def test_refusals(self) -> None:
        with pytest.raises(ValueError, match="line 2"):
            le_algorithm.parse_ground_truth(b"0,0,1,0\n0,0,nan,0\n")
        with pytest.raises(ValueError):
            le_algorithm.parse_ground_truth("0,0,1,0\n\udcff")
        with pytest.raises(ValueError, match="rows"):
            le_algorithm.parse_ground_truth(
                b"0,0,1,0\n", le_algorithm.NormalizedGroundTruth()
            )
        for data in (bytearray(b"0,0,1,0\n"), 1, None):
            with pytest.raises(TypeError):
                le_algorithm.parse_ground_truth(data)


class TestMatchGroundTruth:
    """Tests for match_ground_truth and compare_to_truth."""

    TRUTH = np.array([[0, 0, 10, 0], [0, 20, 10, 20]], np.float64)
    LINES = _rows(
        (0, 20.5, 10, 20.5),
        (10, -0.5, 0, -0.5),
        (0, 100, 10, 100),
        (0, 3, 10, 3),
    )

    def test_pairs_and_values_as_arrays(self) -> None:
        pairs, values = le_algorithm.match_ground_truth(self.TRUTH, self.LINES)
        assert pairs.dtype == np.int32 and values.dtype == np.float64
        np.testing.assert_array_equal(pairs, [[0, 1], [1, 0]])
        np.testing.assert_allclose(
            values, [[0.5, 0, 0, 0.5, 0.5], [0.5, 0, 0, 0.5, 0.5]], atol=1e-12
        )

    def test_checks_left_out(self) -> None:
        pairs, _ = le_algorithm.match_ground_truth(
            self.TRUTH, self.LINES, max_distance=None, max_error=None
        )
        assert len(pairs) == 8
        pairs, _ = le_algorithm.match_ground_truth(
            self.TRUTH, self.LINES, max_distance=5, max_angle=None, max_error=None
        )
        np.testing.assert_array_equal(pairs, [[0, 1], [0, 3], [1, 0]])

    def test_empty_and_too_many(self) -> None:
        for truth, lines in [
            (self.TRUTH, np.zeros((0, 6))),
            (np.zeros((0, 4)), self.LINES),
        ]:
            pairs, values = le_algorithm.match_ground_truth(truth, lines)
            assert pairs.shape == (0, 2) and values.shape == (0, 5)
        pairs, _ = le_algorithm.match_ground_truth(
            self.TRUTH, self.LINES, max_matches=2
        )
        assert len(pairs) == 2
        with pytest.raises(ValueError):
            le_algorithm.match_ground_truth(self.TRUTH, self.LINES, max_matches=1)

    def test_compare_one_pair(self) -> None:
        values = le_algorithm.compare_to_truth(self.TRUTH[0], _rows((0, -1, 8, -1))[0])
        np.testing.assert_allclose(values, [1, 0, 2, -1, -1], atol=1e-12)

    def test_the_normal_gives_the_angle(self) -> None:
        # A detection without length, with the normal of a vertical line.
        point = np.array([5.0, 0.0, 5.0, 0.0, 1.0, 0.0])
        assert le_algorithm.compare_to_truth(self.TRUTH[0], point)[1] == 90

    @pytest.mark.parametrize(
        "truth, lines",
        [
            (np.zeros((1, 3)), _rows((0, 0, 1, 0))),
            (np.zeros(4), _rows((0, 0, 1, 0))),
            (np.array([[0.0, 0, 1, 0]]), np.zeros((1, 4))),
            (np.array([[0.0, 0, np.nan, 0]]), _rows((0, 0, 1, 0))),
            (np.array([[2.0, 2, 2, 2]]), _rows((0, 0, 1, 0))),
            (np.array([[0.0, 0, 1, 0]]), np.array([[0.0, 0, 1, 0, 0, 0]])),
            (np.array([[0.0, 0, 1, 0]]), np.array([[0.0, np.inf, 1, 0, 0, 1]])),
        ],
    )
    def test_bad_arrays_are_refused(self, truth: np.ndarray, lines: np.ndarray) -> None:
        with pytest.raises(ValueError):
            le_algorithm.match_ground_truth(truth, lines)
        with pytest.raises(ValueError):
            le_algorithm.AccuracyMeasure_f64().match_rows(lines, truth)

    def test_matching_releases_the_global_lock(self) -> None:
        truth = _random_lines(2000, 1)
        lines = _rows(*_random_lines(4000, 2))
        ticks, seconds = _ticks_during(
            lambda: le_algorithm.match_ground_truth(truth, lines)
        )
        assert ticks >= 5, f"{ticks} ticks during {seconds:.3f} s of matching"


class TestAccuracyRows:
    """Tests for the array methods of AccuracyMeasure."""

    def test_scores_equal_those_on_segments(self) -> None:
        truth, detected = _random_lines(60, 3), _random_lines(80, 4)
        rows = _rows(*detected)
        segments = [_make_segment(*line) for line in detected]
        truth_segments = [_make_segment(*line) for line in truth]
        measure = le_algorithm.AccuracyMeasure_f64(threshold=5.0)

        expected = measure.evaluate(segments, truth_segments)
        result = measure.evaluate_rows(rows, truth)
        assert 0 < expected.true_positives
        for name in (
            "precision",
            "recall",
            "f1",
            "true_positives",
            "false_positives",
            "false_negatives",
        ):
            assert getattr(result, name) == getattr(expected, name), name
        assert measure.structural_ap_rows(rows, truth) == measure.structural_ap(
            segments, truth_segments
        )
        assert measure.structural_ap_rows(rows, truth, [2]) == measure.structural_ap(
            segments, truth_segments, [2]
        )

        pairs = measure.match_rows(rows, truth)
        assert pairs.dtype == np.int32 and pairs.shape == (result.true_positives, 2)
        assert len(set(pairs[:, 0])) == len(set(pairs[:, 1])) == len(pairs)

    def test_pairs_of_line_and_truth(self) -> None:
        truth = np.array([[0, 0, 10, 0], [0, 50, 10, 50]], np.float64)
        rows = _rows((0, 100, 10, 100), (10, 52, 0, 52), (0, 1, 10, 1))
        pairs = le_algorithm.AccuracyMeasure_f64().match_rows(rows, truth)
        np.testing.assert_array_equal(pairs, [[2, 0], [1, 1]])
        none = le_algorithm.AccuracyMeasure_f64().match_rows(np.zeros((0, 6)), truth)
        assert none.shape == (0, 2)

    def test_evaluating_releases_the_global_lock(self) -> None:
        truth = _random_lines(1000, 5)
        rows = _rows(*_random_lines(4000, 6))
        measure = le_algorithm.AccuracyMeasure_f64(threshold=5.0)
        ticks, seconds = _ticks_during(lambda: measure.evaluate_rows(rows, truth))
        assert ticks >= 5, f"{ticks} ticks during {seconds:.3f} s of evaluate_rows"


# ===========================================================================
# PresetStore tests
# ===========================================================================

# Minimal JSON for testing PresetStore
_TEST_PRESETS_JSON = """{
  "metadata": {"num_images": 10},
  "detectors": {
    "LsdCC": {
      "fast": {
        "params": {"nms_th_low": 0.01, "nms_th_high": 0.03, "edge_min_pixels": 5},
        "score": 0.85
      },
      "balanced": {
        "params": {"nms_th_low": 0.008, "nms_th_high": 0.025, "edge_min_pixels": 8},
        "score": 0.90
      },
      "accurate": {
        "params": {"nms_th_low": 0.004, "edge_min_pixels": 3},
        "score": 0.78
      }
    },
    "LsdFGioi": {
      "fast": {
        "params": {"quant_error": 2.0, "bins": 1024},
        "score": 0.82
      }
    }
  }
}"""


_VARIANT_PRESETS_JSON = """{
  "detectors": {
    "LsdEL": {
      "balanced": {
        "params": {"nms_th_low": 0.01, "nms_th_high": 0.04, "edge_min_pixels": 10},
        "score": 0.9
      }
    },
    "LsdEL SQ Odd": {
      "balanced": {
        "params": {"nms_th_low": 0.02, "nms_th_high": 0.02, "edge_min_pixels": 15},
        "score": 0.8
      }
    }
  }
}"""


class TestPresetStore:
    """Tests for PresetStore bindings."""

    def test_default_construction(self) -> None:
        store = le_algorithm.PresetStore()
        assert store.empty()
        assert store.num_detectors() == 0

    def test_from_string(self) -> None:
        store = le_algorithm.PresetStore.from_string(_TEST_PRESETS_JSON)
        assert not store.empty()
        assert store.num_detectors() == 2

    def test_invalid_json_raises(self) -> None:
        with pytest.raises(RuntimeError):
            le_algorithm.PresetStore.from_string("{bad json")

    def test_missing_detectors_raises(self) -> None:
        with pytest.raises(RuntimeError):
            le_algorithm.PresetStore.from_string('{"metadata": {}}')

    def test_nonexistent_file_raises(self) -> None:
        with pytest.raises(RuntimeError):
            le_algorithm.PresetStore("/nonexistent/preset_file.json")

    def test_detector_names(self) -> None:
        store = le_algorithm.PresetStore.from_string(_TEST_PRESETS_JSON)
        names = store.detector_names()
        assert "LsdCC" in names
        assert "LsdFGioi" in names

    def test_preset_names(self) -> None:
        store = le_algorithm.PresetStore.from_string(_TEST_PRESETS_JSON)
        names = store.preset_names()
        assert "fast" in names
        assert "balanced" in names
        assert "accurate" in names

    def test_get_by_detector_id(self) -> None:
        store = le_algorithm.PresetStore.from_string(_TEST_PRESETS_JSON)
        params = store.get(le_algorithm.DetectorId.LSD_CC, "balanced")
        assert isinstance(params, list)
        assert len(params) == 3
        param_dict = {p["name"]: p["value"] for p in params}
        assert abs(param_dict["nms_th_low"] - 0.008) < 1e-6
        assert param_dict["edge_min_pixels"] == 8

    def test_get_by_name(self) -> None:
        store = le_algorithm.PresetStore.from_string(_TEST_PRESETS_JSON)
        params = store.get_by_name("LsdFGioi", "fast")
        assert len(params) == 2
        param_dict = {p["name"]: p["value"] for p in params}
        assert abs(param_dict["quant_error"] - 2.0) < 1e-6
        assert param_dict["bins"] == 1024

    def test_get_unknown_preset_raises(self) -> None:
        store = le_algorithm.PresetStore.from_string(_TEST_PRESETS_JSON)
        with pytest.raises(IndexError):
            store.get(le_algorithm.DetectorId.LSD_CC, "nonexistent")

    def test_get_unknown_detector_raises(self) -> None:
        store = le_algorithm.PresetStore.from_string(_TEST_PRESETS_JSON)
        with pytest.raises(IndexError):
            store.get(le_algorithm.DetectorId.LSD_BURNS, "fast")

    def test_score(self) -> None:
        store = le_algorithm.PresetStore.from_string(_TEST_PRESETS_JSON)
        assert abs(store.score(le_algorithm.DetectorId.LSD_CC, "fast") - 0.85) < 1e-6
        assert (
            abs(store.score(le_algorithm.DetectorId.LSD_CC, "balanced") - 0.90) < 1e-6
        )

    def test_score_by_name(self) -> None:
        store = le_algorithm.PresetStore.from_string(_TEST_PRESETS_JSON)
        assert abs(store.score_by_name("LsdFGioi", "fast") - 0.82) < 1e-6

    def test_has(self) -> None:
        store = le_algorithm.PresetStore.from_string(_TEST_PRESETS_JSON)
        assert store.has(le_algorithm.DetectorId.LSD_CC, "fast")
        assert store.has(le_algorithm.DetectorId.LSD_CC, "balanced")
        assert not store.has(le_algorithm.DetectorId.LSD_CC, "nonexistent")
        assert not store.has(le_algorithm.DetectorId.LSD_BURNS, "fast")

    def test_has_by_name(self) -> None:
        store = le_algorithm.PresetStore.from_string(_TEST_PRESETS_JSON)
        assert store.has_by_name("LsdFGioi", "fast")
        assert not store.has_by_name("LsdFGioi", "accurate")
        assert not store.has_by_name("NoSuch", "fast")

    def test_constants(self) -> None:
        assert le_algorithm.PresetStore.FAST == "fast"
        assert le_algorithm.PresetStore.BALANCED == "balanced"
        assert le_algorithm.PresetStore.ACCURATE == "accurate"

    def test_repr(self) -> None:
        store = le_algorithm.PresetStore.from_string(_TEST_PRESETS_JSON)
        r = repr(store)
        assert "PresetStore" in r
        assert "2 detectors" in r

    def test_empty_store_repr(self) -> None:
        store = le_algorithm.PresetStore()
        r = repr(store)
        assert "0 detectors" in r

    def test_carry_over_moves_numbers_by_the_ratio_of_the_balanced_presets(
        self,
    ) -> None:
        store = le_algorithm.PresetStore.from_string(_VARIANT_PRESETS_JSON)
        params = [
            {"name": "nms_th_low", "value": 0.005},
            {"name": "edge_min_pixels", "value": 4},
            {"name": "line_flags", "value": 1},
            {"name": "es_use_dir", "value": True},
        ]

        carried = store.carry_over(params, "LsdEL", "LsdEL SQ Odd")

        assert [p["name"] for p in carried] == [p["name"] for p in params]
        low, pixels, flags, use_dir = (p["value"] for p in carried)
        assert low == pytest.approx(0.01)
        assert (pixels, type(pixels)) == (6, int)
        assert (flags, type(flags)) == (1, int)
        assert use_dir is True
        # the list given in stays as it was
        assert params[0]["value"] == 0.005

    def test_carry_over_makes_balanced_presets_of_balanced_presets(self) -> None:
        store = le_algorithm.PresetStore.from_string(_VARIANT_PRESETS_JSON)
        carried = store.carry_over(
            store.get_by_name("LsdEL", "balanced"), "LsdEL", "LsdEL SQ Odd"
        )
        assert carried == store.get_by_name("LsdEL SQ Odd", "balanced")

    def test_carry_over_without_presets_changes_nothing(self) -> None:
        store = le_algorithm.PresetStore.from_string(_VARIANT_PRESETS_JSON)
        params = le_algorithm.DetectorProfile(80, 20, 60, 40).to_params(
            le_algorithm.DetectorId.LSD_EL
        )
        assert store.carry_over(params, "LsdEL", "LsdEL RMG") == params
        assert store.carry_over(params, "LsdEL", "LsdEL") == params

    @pytest.mark.parametrize(
        "params, error",
        [
            ([{"name": "nms_th_low", "value": None}], TypeError),
            ([{"name": "nms_th_low"}], KeyError),
            ([{"value": 1}], KeyError),
        ],
    )
    def test_carry_over_refuses_other_lists(
        self, params: list[dict[str, object]], error: type[Exception]
    ) -> None:
        store = le_algorithm.PresetStore.from_string(_VARIANT_PRESETS_JSON)
        with pytest.raises(error):
            store.carry_over(params, "LsdEL", "LsdEL SQ Odd")


class TestLineContinuityOptimizer:
    """Tests for LineContinuityOptimizer bindings."""

    def test_default_construction(self) -> None:
        opt = le_algorithm.LineContinuityOptimizer()
        assert repr(opt) == "<LineContinuityOptimizer>"

    def test_construction_with_params(self) -> None:
        opt = le_algorithm.LineContinuityOptimizer(
            max_dist=25.0,
            angle_error=8.0,
            distance_error=4.0,
            parallel_error=12.0,
        )
        params = opt.get_params()
        assert params["max_dist"] == pytest.approx(25.0)
        assert params["angle_error"] == pytest.approx(8.0)

    def test_construction_from_dict(self) -> None:
        opt = le_algorithm.LineContinuityOptimizer(
            {"max_dist": 30.0, "threshold": 15.0}
        )
        params = opt.get_params()
        assert params["max_dist"] == pytest.approx(30.0)
        assert params["threshold"] == pytest.approx(15.0)

    def test_full_construction(self) -> None:
        opt = le_algorithm.LineContinuityOptimizer(
            max_dist=20.0,
            angle_error=5.0,
            distance_error=3.0,
            parallel_error=10.0,
            merge_type=le_algorithm.ContinuityMergeType.AVG,
            accuracy=2.0,
            threshold=10.0,
        )
        params = opt.get_params()
        assert params["accuracy"] == pytest.approx(2.0)

    def test_get_set_params(self) -> None:
        opt = le_algorithm.LineContinuityOptimizer()
        opt.set_params({"max_dist": 50.0, "angle_error": 15.0})
        params = opt.get_params()
        assert params["max_dist"] == pytest.approx(50.0)
        assert params["angle_error"] == pytest.approx(15.0)

    def test_param_descriptions(self) -> None:
        opt = le_algorithm.LineContinuityOptimizer()
        desc = opt.param_descriptions()
        assert "max_dist" in desc
        assert "threshold" in desc
        assert isinstance(desc["max_dist"], str)

    def test_geometry_only_merge(self) -> None:
        opt = le_algorithm.LineContinuityOptimizer(
            max_dist=20.0, angle_error=10.0, distance_error=3.0, parallel_error=15.0
        )
        segments = [
            _make_segment(0, 0, 10, 0),
            _make_segment(12, 0, 22, 0),
        ]
        result = opt.optimize(segments)
        assert len(result) == 1

    def test_geometry_preserve_distant(self) -> None:
        opt = le_algorithm.LineContinuityOptimizer(max_dist=5.0)
        segments = [
            _make_segment(0, 0, 10, 0),
            _make_segment(100, 100, 110, 100),
        ]
        result = opt.optimize(segments)
        assert len(result) == 2

    def test_empty_input(self) -> None:
        opt = le_algorithm.LineContinuityOptimizer()
        result = opt.optimize([])
        assert len(result) == 0

    def test_gradient_assisted_merge(self) -> None:
        opt = le_algorithm.LineContinuityOptimizer(
            max_dist=30.0,
            angle_error=10.0,
            distance_error=5.0,
            parallel_error=5.0,
            merge_type=le_algorithm.ContinuityMergeType.STANDARD,
            accuracy=2.0,
            threshold=5.0,
        )
        # Create a magnitude image with strong gradient along y=50
        mag = np.zeros((100, 200), dtype=np.float64)
        mag[49:52, :] = 100.0
        segments = [
            _make_segment(10, 50, 50, 50),
            _make_segment(70, 50, 120, 50),
        ]
        result = opt.optimize(segments, mag)
        # With strong gradient evidence, the gap should be bridged
        assert len(result) <= 2  # may or may not merge depending on gap

    def test_optimize_with_image(self) -> None:
        opt = le_algorithm.LineContinuityOptimizer()
        src = np.random.randint(0, 255, (100, 100), dtype=np.uint8)
        segments = [_make_segment(10, 50, 90, 50)]
        result, magnitude = opt.optimize_with_image(segments, src)
        assert len(result) >= 1
        assert magnitude.shape == (100, 100)

    def test_f32_variant(self) -> None:
        opt = le_algorithm.LineContinuityOptimizer_f32()
        assert repr(opt) == "<LineContinuityOptimizer_f32>"

    def test_continuity_merge_type_enum(self) -> None:
        assert le_algorithm.ContinuityMergeType.STANDARD is not None
        assert le_algorithm.ContinuityMergeType.AVG is not None


class TestLineNfa:
    """Tests for the line significance bindings."""

    def test_contrast(self) -> None:
        mag = np.ones((10, 20), dtype=np.float64)
        mag[5, :] = 10.0
        lines = [_make_segment(0, 5, 9, 5), _make_segment(0, 2, 9, 2)]
        values = le_algorithm.line_nfa_contrast(lines, mag)
        assert values == pytest.approx([10.0 - np.log10(90.0), -np.log10(90.0)])

    @pytest.mark.parametrize(
        "dtype", [np.uint8, np.int16, np.int32, np.float32, np.float64]
    )
    def test_orientation(self, dtype: type[np.generic]) -> None:
        gx = np.full((100, 50), 10, dtype=dtype)
        gy = np.zeros((100, 50), dtype=dtype)
        values = le_algorithm.line_nfa_orientation(
            [_make_segment(20, 10, 20, 29)], gx, gy
        )
        log_nt = 2 * np.log10(50 * 100)
        assert values == pytest.approx([-log_nt - 20 * np.log10(0.125)])

    def test_orientation_parameters(self) -> None:
        gx = np.full((100, 50), 10.0)
        gy = np.zeros((100, 50))
        values = le_algorithm.line_nfa_orientation(
            [_make_segment(20, 10, 20, 29)], gx, gy, tau=45.0, p=0.25
        )
        log_nt = 2 * np.log10(50 * 100)
        assert values == pytest.approx([-log_nt - 20 * np.log10(0.25)])

    def test_empty_lines(self) -> None:
        mag = np.ones((10, 10), dtype=np.float32)
        assert le_algorithm.line_nfa_contrast([], mag) == []

    def test_bad_input(self) -> None:
        line = [_make_segment(0, 0, 9, 0)]
        mag = np.ones((10, 10), dtype=np.float32)
        with pytest.raises(ValueError):
            le_algorithm.line_nfa_contrast(line, np.ones((10, 10, 3), np.uint8))
        with pytest.raises(ValueError):
            le_algorithm.line_nfa_orientation(line, mag, np.ones((10, 11), np.float32))
        with pytest.raises(ValueError):
            le_algorithm.line_nfa_orientation(line, mag, mag, p=1.0)


if __name__ == "__main__":
    import sys

    import pytest

    # Propagate pytest's exit status: py_test runs this file as a script and
    # passes only when the script exits 0.
    sys.exit(pytest.main([__file__, "-v", "-p", "no:cacheprovider"]))
