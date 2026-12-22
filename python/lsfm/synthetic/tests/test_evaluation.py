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
    evaluate_ranked_matches,
    evaluate_reconstruction,
    evaluation_summary,
    line_correspondences,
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

    def test_nothing_lies_on_a_segment_without_a_length(self) -> None:
        segments = np.array([[0.0, 0.0, 0.0, 0.0], [90.0, 90.0, 120.0, 90.0]])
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


class TestLineCorrespondences:
    """Tests for the segments of two images that show the same line."""

    REFERENCE = np.array([[0.0, 0.0, 40.0, 0.0]])

    @pytest.mark.parametrize(
        ("target", "expected"),
        [
            ([0.0, 0.0, 40.0, 0.0], True),
            ([5.0, 3.9, 35.0, 3.9], True),
            ([5.0, 4.1, 35.0, 4.1], False),
            # 7 and 9 degrees
            ([0.0, 0.0, 29.78, 3.66], True),
            ([0.0, 0.0, 19.75, 3.13], False),
            # the other way round is another edge
            ([40.0, 0.0, 0.0, 0.0], False),
            # 8 and 4 of 20 px are shared
            ([32.0, 0.0, 52.0, 0.0], True),
            ([36.0, 0.0, 56.0, 0.0], False),
            ([50.0, 0.0, 90.0, 0.0], False),
            # a short piece
            ([10.0, 1.0, 20.0, 1.0], True),
            ([10.0, 0.0, 10.0, 0.0], False),
            ([10.0, 0.0, np.nan, 0.0], False),
        ],
    )
    def test_position_and_direction(self, target: list[float], expected: bool) -> None:
        found = line_correspondences(self.REFERENCE, np.array([target]))
        assert found.shape == (1, 1)
        assert found[0, 0] == expected

    def test_reference_is_mapped(self) -> None:
        # twice as large, a quarter turn, then moved
        homography = np.array([[0.0, -2.0, 100.0], [2.0, 0.0, 10.0], [0.0, 0.0, 1.0]])
        reference = np.array([[0.0, 0.0, 40.0, 0.0], [0.0, 30.0, 40.0, 30.0]])
        target = np.array([[40.0, 10.0, 40.0, 90.0], [100.0, 10.0, 100.0, 90.0]])
        np.testing.assert_array_equal(
            line_correspondences(reference, target, homography),
            [[False, True], [True, False]],
        )

    def test_pieces_all_correspond(self) -> None:
        target = np.array([[0.0, 0.0, 18.0, 0.0], [22.0, 0.0, 40.0, 0.0]])
        assert line_correspondences(self.REFERENCE, target).all()

    def test_beyond_the_horizon_is_nothing(self) -> None:
        homography = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [-0.05, 0.0, 1.0]])
        target = np.array([[0.0, 0.0, 40.0, 0.0], [0.0, 0.0, -40.0, 0.0]])
        assert not line_correspondences(self.REFERENCE, target, homography).any()

    @pytest.mark.parametrize("factor", [-1.0, 0.5, -3.0])
    def test_scale_and_sign_of_the_homography_do_not_matter(
        self, factor: float
    ) -> None:
        homography = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [-0.05, 0.0, 1.0]])
        # the first is seen, the second reaches beyond the horizon
        reference = np.array([[0.0, 0.0, 10.0, 0.0], [0.0, 0.0, 40.0, 0.0]])
        target = np.array([[0.0, 0.0, 20.0, 0.0]])
        np.testing.assert_array_equal(
            line_correspondences(reference, target, factor * homography),
            [[True], [False]],
        )

    def test_empty_and_wrong_shapes(self) -> None:
        none = np.empty((0, 4))
        assert line_correspondences(none, self.REFERENCE).shape == (0, 1)
        assert line_correspondences(self.REFERENCE, none).shape == (1, 0)
        with pytest.raises(ValueError, match="reference"):
            line_correspondences(np.zeros((2, 2)), none)
        with pytest.raises(ValueError, match="target"):
            line_correspondences(none, np.zeros(4))
        with pytest.raises(ValueError, match="homography"):
            line_correspondences(none, none, np.eye(2))
        for homography in (np.zeros((3, 3)), np.full((3, 3), np.nan)):
            with pytest.raises(ValueError, match="invertible"):
                line_correspondences(none, none, homography)


class TestEvaluateRankedMatches:
    """Tests for the score of a ranked list of matches."""

    def test_wrong_match_lowers_the_later_ones(self) -> None:
        # four segments have a counterpart, the fifth has none
        correct = np.eye(5, dtype=bool)
        correct[4, 4] = False
        matches = np.array([[0, 0], [1, 2], [2, 2], [4, 4]])
        metrics = evaluate_ranked_matches(matches, correct, top=2)
        # correct at ranks 1 and 3, out of 4 possible
        assert metrics.average_precision == pytest.approx((1 + 2 / 3) / 4)
        # 2 correct among 3 matches and 4 possible
        assert metrics.best_f1 == pytest.approx(2 * 2 / (3 + 4))
        assert metrics.top_precision == pytest.approx(0.5)
        assert (metrics.n_correct, metrics.n_matches, metrics.n_possible) == (2, 4, 4)

    def test_order_matters(self) -> None:
        correct = np.eye(3, dtype=bool)
        good_first = evaluate_ranked_matches(np.array([[0, 0], [1, 2]]), correct)
        bad_first = evaluate_ranked_matches(np.array([[1, 2], [0, 0]]), correct)
        assert good_first.average_precision == pytest.approx(1 / 3)
        assert bad_first.average_precision == pytest.approx(1 / 6)

    def test_any_counterpart_counts_once(self) -> None:
        correct = np.array([[True, True], [False, False]])
        metrics = evaluate_ranked_matches(np.array([[0, 1]]), correct)
        assert metrics.average_precision == 1
        assert metrics.n_possible == 1

    def test_nothing_matched_or_nothing_to_match(self) -> None:
        none = np.empty((0, 2), dtype=int)
        metrics = evaluate_ranked_matches(none, np.eye(2, dtype=bool))
        assert (metrics.average_precision, metrics.best_f1) == (0, 0)
        assert metrics.top_precision == 0
        impossible = np.zeros((2, 2), dtype=bool)
        metrics = evaluate_ranked_matches(np.array([[0, 0]]), impossible)
        assert math.isnan(metrics.average_precision)
        assert metrics.best_f1 == 0

    def test_refuses_wrong_arguments(self) -> None:
        correct = np.eye(2, dtype=bool)
        with pytest.raises(ValueError, match="matches"):
            evaluate_ranked_matches(np.array([0, 1]), correct)
        with pytest.raises(ValueError, match="correct"):
            evaluate_ranked_matches(np.array([[0, 1]]), correct[0])
        with pytest.raises(ValueError, match="at most once"):
            evaluate_ranked_matches(np.array([[0, 1], [0, 0]]), correct)
        with pytest.raises(ValueError, match="top"):
            evaluate_ranked_matches(np.array([[0, 1]]), correct, top=0)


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
