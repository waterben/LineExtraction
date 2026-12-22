"""Tests for evaluation metrics."""

import math

import numpy as np
import pytest

import le_geometry

from lsfm.synthetic.evaluation import (
    DetectionMetrics,
    MatchMetrics,
    ReconstructionMetrics,
    annotated_junctions,
    evaluate_detection,
    evaluate_junctions,
    evaluate_reconstruction,
    evaluation_summary,
)


def _seg(x1: float, y1: float, x2: float, y2: float) -> le_geometry.LineSegment_f64:
    return le_geometry.LineSegment_f64.from_endpoints(x1, y1, x2, y2)


def _seg3d(
    x1: float, y1: float, z1: float, x2: float, y2: float, z2: float
) -> le_geometry.LineSegment3_f64:
    return le_geometry.LineSegment3_f64.from_endpoints(x1, y1, z1, x2, y2, z2)


class TestEvaluateDetection:
    """Tests for 2D detection evaluation."""

    def test_perfect_detection(self) -> None:
        segs = [_seg(0, 0, 100, 0), _seg(0, 0, 0, 100)]
        metrics = evaluate_detection(segs, segs)
        assert metrics.precision == pytest.approx(1.0)
        assert metrics.recall == pytest.approx(1.0)
        assert metrics.f1 == pytest.approx(1.0)

    def test_no_detections(self) -> None:
        gt = [_seg(0, 0, 100, 0)]
        metrics = evaluate_detection([], gt)
        assert metrics.precision == pytest.approx(0.0)
        assert metrics.recall == pytest.approx(0.0)

    def test_returns_dataclass(self) -> None:
        metrics = evaluate_detection([_seg(0, 0, 10, 0)], [_seg(0, 0, 10, 0)])
        assert isinstance(metrics, DetectionMetrics)

    def test_float_segments_promoted_to_f64(self) -> None:
        """LsdCC returns float LineSegment; AccuracyMeasure needs f64."""
        f32_seg = le_geometry.LineSegment.from_endpoints(0.0, 0.0, 100.0, 0.0)
        gt = [_seg(0, 0, 100, 0)]
        metrics = evaluate_detection([f32_seg], gt)
        assert metrics.precision == pytest.approx(1.0)
        assert metrics.recall == pytest.approx(1.0)


class TestEvaluateJunctions:
    """Tests for 2D junction evaluation."""

    def test_counts_each_junction_once(self) -> None:
        known = np.array([[10.0, 10.0], [50.0, 50.0], [90.0, 10.0]])
        # two near the first, one near the second, one near none
        detected = np.array([[11.0, 10.0], [10.0, 10.5], [50.0, 48.5], [70.0, 70.0]])
        metrics = evaluate_junctions(detected, known, threshold=2.0)
        assert metrics.true_positives == 2
        assert metrics.false_positives == 2
        assert metrics.false_negatives == 1
        assert metrics.precision == pytest.approx(0.5)
        assert metrics.recall == pytest.approx(2 / 3)
        assert metrics.f1 == pytest.approx(4 / 7)
        assert metrics.rmse == pytest.approx(math.sqrt((0.5**2 + 1.5**2) / 2))
        assert math.isnan(metrics.normalized_error)

    def test_normalized_error_is_two_for_a_right_covariance(self) -> None:
        rng = np.random.default_rng(4)
        covariance = np.array([[0.09, 0.03], [0.03, 0.04]])
        known = np.stack(np.meshgrid(np.arange(50), np.arange(40)), -1)
        known = known.reshape(-1, 2) * 20.0
        detected = known + rng.multivariate_normal([0, 0], covariance, len(known))
        covariances = np.tile(covariance, (len(known), 1, 1))
        metrics = evaluate_junctions(detected, known, 5.0, covariances)
        assert metrics.recall == 1.0
        assert metrics.normalized_error == pytest.approx(2, abs=0.2)
        metrics = evaluate_junctions(detected, known, 5.0, covariances / 4)
        assert metrics.normalized_error == pytest.approx(8, abs=0.8)

    def test_empty_input(self) -> None:
        nothing, known = np.empty((0, 2)), np.array([[1.0, 2.0]])
        missed = evaluate_junctions(nothing, known)
        assert (missed.precision, missed.recall, missed.false_negatives) == (0, 0, 1)
        spurious = evaluate_junctions(known, nothing)
        assert (spurious.precision, spurious.false_positives) == (0, 1)
        assert math.isnan(spurious.rmse)

    def test_refuses_wrong_arrays(self) -> None:
        points = np.zeros((3, 2))
        with pytest.raises(ValueError, match="gt_junctions"):
            evaluate_junctions(points, np.zeros((3, 3)))
        with pytest.raises(ValueError, match="covariances"):
            evaluate_junctions(points, points, covariances=np.zeros((2, 2, 2)))
        for covariance in ([[0, 0], [0, 0]], [[-1, 0], [0, -1]], [[1, 0.5], [0, 1]]):
            covariances = np.tile(np.array(covariance, dtype=float), (3, 1, 1))
            with pytest.raises(ValueError, match="positive definite"):
                evaluate_junctions(points, points, covariances=covariances)

    def test_accepts_nested_lists(self) -> None:
        metrics = evaluate_junctions(
            [[1, 2]],  # type: ignore[arg-type]
            [[2, 2]],  # type: ignore[arg-type]
            covariances=[[[4, 0], [0, 1]]],  # type: ignore[arg-type]
        )
        assert metrics.normalized_error == pytest.approx(0.25)


class TestAnnotatedJunctions:
    """Tests for the junctions annotated segments imply."""

    def test_corner_of_two_segments(self) -> None:
        segments = np.array([[10.0, 10.0, 50.0, 10.0], [50.0, 11.0, 50.0, 40.0]])
        np.testing.assert_allclose(annotated_junctions(segments), [[50.0, 10.5]])

    def test_end_on_the_interior_of_another_segment(self) -> None:
        segments = np.array([[0.0, 50.0, 100.0, 50.0], [40.0, 51.5, 40.0, 90.0]])
        np.testing.assert_allclose(annotated_junctions(segments), [[40.0, 51.5]])
        # farther from the line than the tolerance
        assert annotated_junctions(segments, tolerance=1.0).shape == (0, 2)

    @pytest.mark.parametrize("x", [37.5, 38.5, 39.5])
    def test_end_beside_another_segment_near_its_end(self, x: float) -> None:
        # 1.5 px off the segment, whether or not its end is in reach too
        segments = np.array([[0.0, 0.0, 40.0, 0.0], [x, 1.5, x, 40.0]])
        assert annotated_junctions(segments).shape == (1, 2)

    def test_free_ends_give_nothing(self) -> None:
        segments = np.array([[0.0, 0.0, 40.0, 0.0], [44.0, 0.0, 44.0, 30.0]])
        assert annotated_junctions(segments).shape == (0, 2)

    def test_both_ends_of_one_short_segment_are_no_junction(self) -> None:
        segments = np.array([[10.0, 10.0, 11.0, 10.0]])
        assert annotated_junctions(segments).shape == (0, 2)

    def test_crossing_without_an_end_is_no_junction(self) -> None:
        segments = np.array([[0.0, 0.0, 40.0, 40.0], [0.0, 40.0, 40.0, 0.0]])
        assert annotated_junctions(segments).shape == (0, 2)

    def test_close_ends_are_clustered_transitively(self) -> None:
        # the outer two ends are 3 px apart, the one between them joins them
        segments = np.array(
            [
                [50.0, 50.0, 10.0, 50.0],
                [51.5, 50.0, 51.5, 90.0],
                [53.0, 50.0, 90.0, 20.0],
            ]
        )
        np.testing.assert_allclose(annotated_junctions(segments), [[51.5, 50.0]])

    def test_empty_input(self) -> None:
        assert annotated_junctions(np.empty((0, 4))).shape == (0, 2)

    def test_refuses_wrong_arguments(self) -> None:
        with pytest.raises(ValueError, match=r"\(N, 4\)"):
            annotated_junctions(np.zeros((3, 2)))
        with pytest.raises(ValueError, match="finite"):
            annotated_junctions(np.array([[0.0, 0.0, np.nan, 1.0]]))
        for tolerance in (-1.0, float("nan")):
            with pytest.raises(ValueError, match="tolerance"):
                annotated_junctions(np.zeros((1, 4)), tolerance=tolerance)


class TestEvaluateReconstruction:
    """Tests for 3D reconstruction evaluation."""

    def test_perfect_reconstruction(self) -> None:
        gt = [_seg3d(0, 0, 0, 1, 0, 0), _seg3d(0, 0, 0, 0, 1, 0)]
        metrics = evaluate_reconstruction(gt, gt, distance_threshold=1.0)
        assert metrics.distance_mean == pytest.approx(0.0)
        assert metrics.n_matched == 2

    def test_empty_reconstruction(self) -> None:
        gt = [_seg3d(0, 0, 0, 1, 0, 0)]
        metrics = evaluate_reconstruction([], gt)
        assert metrics.n_matched == 0
        assert metrics.n_gt == 1

    def test_returns_dataclass(self) -> None:
        metrics = evaluate_reconstruction(
            [_seg3d(0, 0, 0, 1, 0, 0)],
            [_seg3d(0, 0, 0, 1, 0, 0)],
        )
        assert isinstance(metrics, ReconstructionMetrics)


class TestEvaluationSummary:
    """Tests for evaluation_summary."""

    def test_empty(self) -> None:
        result = evaluation_summary()
        assert result == {}

    def test_with_detection(self) -> None:
        det = DetectionMetrics(
            precision=0.9,
            recall=0.8,
            f1=0.85,
            true_positives=8,
            false_positives=1,
            false_negatives=2,
        )
        result = evaluation_summary(detection=det)
        assert result["det_precision"] == pytest.approx(0.9)
        assert result["det_f1"] == pytest.approx(0.85)

    def test_combined(self) -> None:
        det = DetectionMetrics(0.9, 0.8, 0.85, 8, 1, 2)
        match = MatchMetrics(0.7, 0.6, 0.65, 6, 10, 12)
        recon = ReconstructionMetrics(0.5, 0.4, 5.0, 4.0, 0.8, 5, 10, 12)
        result = evaluation_summary(detection=det, matching=match, reconstruction=recon)
        assert "det_precision" in result
        assert "match_precision" in result
        assert "recon_dist_mean" in result


if __name__ == "__main__":
    import sys

    import pytest

    # Propagate pytest's exit status: py_test runs this file as a script and
    # passes only when the script exits 0.
    sys.exit(pytest.main([__file__, "-v", "-p", "no:cacheprovider"]))
