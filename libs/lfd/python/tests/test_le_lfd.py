"""Integration tests for the le_lfd Python extension module.

Tests cover:
  - Module import and core types
  - FeatureMatch / DescriptorMatch bindings
  - FdMat / FdLBD descriptor types
  - FdcLBD descriptor creator (gradient input)
  - FdcGenericLR descriptor creator
  - BruteForceLBD / BruteForceLR matchers
  - GlobalRotationFilter
  - StereoLineFilter
  - LineGraphDescriptor / LineGraphMatcher
  - Multi-preset support (float default, double _f64)
"""

from __future__ import annotations

import warnings

import numpy as np
import pytest

import le_geometry
import le_lfd
import le_lsd


# ============================================================================
# Fixtures
# ============================================================================


@pytest.fixture
def square_image_u8() -> np.ndarray:
    """Create a simple 100x100 uint8 image with a white square on black."""
    img = np.zeros((100, 100), dtype=np.uint8)
    img[30:70, 30:70] = 255
    return img


@pytest.fixture
def lines_image_u8() -> np.ndarray:
    """Create a 200x200 uint8 image with several distinct lines."""
    img = np.zeros((200, 200), dtype=np.uint8)
    # Horizontal line
    img[50, 20:180] = 255
    # Vertical line
    img[20:180, 100] = 255
    # Diagonal line
    for i in range(160):
        r = 20 + i
        c = 20 + i
        if r < 200 and c < 200:
            img[r, c] = 255
    return img


def _sobel_x(img: np.ndarray) -> np.ndarray:
    """Compute horizontal Sobel gradient using numpy convolution."""
    kernel = np.array([[-1, 0, 1], [-2, 0, 2], [-1, 0, 1]], dtype=img.dtype)
    from numpy.lib.stride_tricks import sliding_window_view

    padded = np.pad(img, 1, mode="edge")
    windows = sliding_window_view(padded, (3, 3))
    return np.einsum("ijkl,kl->ij", windows, kernel).astype(img.dtype)


def _sobel_y(img: np.ndarray) -> np.ndarray:
    """Compute vertical Sobel gradient using numpy convolution."""
    kernel = np.array([[-1, -2, -1], [0, 0, 0], [1, 2, 1]], dtype=img.dtype)
    from numpy.lib.stride_tricks import sliding_window_view

    padded = np.pad(img, 1, mode="edge")
    windows = sliding_window_view(padded, (3, 3))
    return np.einsum("ijkl,kl->ij", windows, kernel).astype(img.dtype)


def _detect_and_get_gradients(
    img: np.ndarray,
) -> tuple[list, np.ndarray, np.ndarray]:
    """Detect line segments and compute Sobel gradients.

    Returns:
        Tuple of (line_segments, gx, gy).
    """
    det = le_lsd.LsdCC()
    det.detect(img)
    segments = det.line_segments()

    # Compute gradients using numpy Sobel
    img_f = img.astype(np.float32) / 255.0
    gx = _sobel_x(img_f)
    gy = _sobel_y(img_f)
    return segments, gx, gy


# ============================================================================
# Module-level tests
# ============================================================================


class TestModuleImport:
    """Test that the module and its core types are importable."""

    def test_import_module(self) -> None:
        assert hasattr(le_lfd, "FdcLBD")
        assert hasattr(le_lfd, "BruteForceLBD")
        assert hasattr(le_lfd, "GlobalRotationFilter")

    def test_core_constants(self) -> None:
        assert le_lfd.FS_NONE == 0
        assert le_lfd.FS_MASKED != 0

    def test_core_types(self) -> None:
        assert hasattr(le_lfd, "FeatureMatch")
        assert hasattr(le_lfd, "DescriptorMatch")
        assert hasattr(le_lfd, "FdMat")
        assert hasattr(le_lfd, "FdLBD")

    def test_re_exported_geometry(self) -> None:
        assert hasattr(le_lfd, "Line")
        assert hasattr(le_lfd, "LineSegment")

    def test_f64_preset_exists(self) -> None:
        assert hasattr(le_lfd, "FdcLBD_f64")
        assert hasattr(le_lfd, "BruteForceLBD_f64")
        assert hasattr(le_lfd, "GlobalRotationFilter_f64")
        assert hasattr(le_lfd, "FeatureMatch_f64")


# ============================================================================
# FeatureMatch / DescriptorMatch tests
# ============================================================================


class TestFeatureMatch:
    """Test FeatureMatch struct bindings."""

    def test_default_construction(self) -> None:
        m = le_lfd.FeatureMatch()
        assert m.query_idx == -1
        assert m.match_idx == -1
        assert m.filter_state == le_lfd.FS_NONE

    def test_construction_with_args(self) -> None:
        m = le_lfd.FeatureMatch(query_idx=3, match_idx=7, filter_state=le_lfd.FS_MASKED)
        assert m.query_idx == 3
        assert m.match_idx == 7
        assert m.filter_state == le_lfd.FS_MASKED

    def test_repr(self) -> None:
        m = le_lfd.FeatureMatch(query_idx=1, match_idx=2)
        r = repr(m)
        assert "FeatureMatch" in r
        assert "1" in r
        assert "2" in r


class TestDescriptorMatch:
    """Test DescriptorMatch struct bindings."""

    def test_default_construction(self) -> None:
        m = le_lfd.DescriptorMatch()
        assert m.query_idx == -1
        assert m.match_idx == -1
        assert m.distance > 1e30  # max float

    def test_construction_with_distance(self) -> None:
        m = le_lfd.DescriptorMatch(query_idx=0, match_idx=1, distance=0.5)
        assert m.query_idx == 0
        assert m.match_idx == 1
        assert abs(m.distance - 0.5) < 1e-6

    def test_inherits_feature_match(self) -> None:
        m = le_lfd.DescriptorMatch(query_idx=0, match_idx=1, distance=1.0)
        assert m.filter_state == le_lfd.FS_NONE

    def test_ordering(self) -> None:
        a = le_lfd.DescriptorMatch(query_idx=0, match_idx=0, distance=1.0)
        b = le_lfd.DescriptorMatch(query_idx=0, match_idx=1, distance=2.0)
        assert a < b

    def test_repr(self) -> None:
        m = le_lfd.DescriptorMatch(query_idx=0, match_idx=1, distance=0.5)
        r = repr(m)
        assert "DescriptorMatch" in r


# ============================================================================
# FdMat / FdLBD descriptor type tests
# ============================================================================


class TestFdMat:
    """Test FdMat descriptor bindings."""

    def test_default_construction(self) -> None:
        d = le_lfd.FdMat()
        assert d.data is not None

    def test_from_numpy(self) -> None:
        arr = np.random.randn(1, 32).astype(np.float32)
        d = le_lfd.FdMat(arr)
        assert d.data.shape == (1, 32)

    def test_name(self) -> None:
        d = le_lfd.FdMat()
        assert isinstance(d.name(), str)


class TestFdLBD:
    """Test FdLBD descriptor bindings."""

    def test_default_construction(self) -> None:
        d = le_lfd.FdLBD()
        assert d.data is not None

    def test_from_numpy(self) -> None:
        arr = np.random.randn(1, 72).astype(np.float32)
        d = le_lfd.FdLBD(arr)
        assert d.data.shape == (1, 72)

    def test_name_is_lbd(self) -> None:
        d = le_lfd.FdLBD()
        assert "LBD" in d.name()

    def test_distance(self) -> None:
        a_data = np.ones((1, 72), dtype=np.float32)
        b_data = np.zeros((1, 72), dtype=np.float32)
        a = le_lfd.FdLBD(a_data)
        b = le_lfd.FdLBD(b_data)
        dist = a.distance(b)
        assert dist > 0.0

    def test_distance_self_is_zero(self) -> None:
        d_data = np.ones((1, 72), dtype=np.float32)
        d = le_lfd.FdLBD(d_data)
        assert abs(d.distance(d)) < 1e-6


# ============================================================================
# FdcLBD (LBD descriptor creator) tests
# ============================================================================


class TestFdcLBD:
    """Test LBD descriptor creator bindings."""

    def test_construction_from_gradients(self, square_image_u8: np.ndarray) -> None:
        segments, gx, gy = _detect_and_get_gradients(square_image_u8)
        assert len(segments) > 0
        creator = le_lfd.FdcLBD(gx, gy)
        assert creator.size() > 0

    def test_create_list(self, square_image_u8: np.ndarray) -> None:
        segments, gx, gy = _detect_and_get_gradients(square_image_u8)
        creator = le_lfd.FdcLBD(gx, gy)
        descs = creator.create_list(segments)
        assert len(descs) == len(segments)
        assert all(isinstance(d, le_lfd.FdLBD) for d in descs)

    def test_create_mat(self, square_image_u8: np.ndarray) -> None:
        segments, gx, gy = _detect_and_get_gradients(square_image_u8)
        creator = le_lfd.FdcLBD(gx, gy)
        mat = creator.create_mat(segments)
        assert isinstance(mat, np.ndarray)
        assert mat.shape[0] == len(segments)

    def test_create_single(self, square_image_u8: np.ndarray) -> None:
        segments, gx, gy = _detect_and_get_gradients(square_image_u8)
        creator = le_lfd.FdcLBD(gx, gy)
        desc = creator.create_single(segments[0])
        assert isinstance(desc, le_lfd.FdLBD)

    def test_custom_band_params(self, square_image_u8: np.ndarray) -> None:
        segments, gx, gy = _detect_and_get_gradients(square_image_u8)
        creator = le_lfd.FdcLBD(gx, gy, num_band=5, width_band=5)
        descs = creator.create_list(segments)
        assert len(descs) == len(segments)

    def test_construction_from_dict(self, square_image_u8: np.ndarray) -> None:
        segments, gx, gy = _detect_and_get_gradients(square_image_u8)
        data = {"gx": gx, "gy": gy}
        creator = le_lfd.FdcLBD(data)
        descs = creator.create_list(segments)
        assert len(descs) > 0

    def test_create_list_masked(self, square_image_u8: np.ndarray) -> None:
        segments, gx, gy = _detect_and_get_gradients(square_image_u8)
        creator = le_lfd.FdcLBD(gx, gy)
        # Mask: include only first half
        mask = [1 if i < len(segments) // 2 else 0 for i in range(len(segments))]
        descs = creator.create_list_masked(segments, mask)
        assert len(descs) > 0


# ============================================================================
# FdcGenericLR (LR descriptor creator) tests
# ============================================================================


class TestFdcGenericLR:
    """Test LR descriptor creator bindings."""

    def test_construction_from_dict(self, square_image_u8: np.ndarray) -> None:
        segments, gx, gy = _detect_and_get_gradients(square_image_u8)
        img_f = square_image_u8.astype(np.float32) / 255.0
        data = {"gx": gx, "gy": gy, "img": img_f}
        creator = le_lfd.FdcGenericLR(data)
        assert creator.size() > 0

    def test_create_list(self, square_image_u8: np.ndarray) -> None:
        segments, gx, gy = _detect_and_get_gradients(square_image_u8)
        img_f = square_image_u8.astype(np.float32) / 255.0
        data = {"gx": gx, "gy": gy, "img": img_f}
        creator = le_lfd.FdcGenericLR(data)
        descs = creator.create_list(segments)
        assert len(descs) == len(segments)

    def test_create_mat(self, square_image_u8: np.ndarray) -> None:
        segments, gx, gy = _detect_and_get_gradients(square_image_u8)
        img_f = square_image_u8.astype(np.float32) / 255.0
        data = {"gx": gx, "gy": gy, "img": img_f}
        creator = le_lfd.FdcGenericLR(data)
        mat = creator.create_mat(segments)
        assert isinstance(mat, np.ndarray)
        assert mat.shape[0] == len(segments)


class TestArrayTypes:
    """The creators convert an array of another type than the one they read."""

    def test_int16_gradients_and_uint8_image_give_the_float_descriptors(
        self, square_image_u8: np.ndarray
    ) -> None:
        segments, gx, gy = _detect_and_get_gradients(square_image_u8)
        gx16, gy16 = (np.rint(g * 255).astype(np.int16) for g in (gx, gy))
        floats = {
            "gx": gx16.astype(np.float32),
            "gy": gy16.astype(np.float32),
            "img": square_image_u8.astype(np.float32),
        }
        integers = {"gx": gx16, "gy": gy16, "img": square_image_u8}

        lbd = le_lfd.FdcLBD(floats["gx"], floats["gy"]).create_mat(segments)
        np.testing.assert_array_equal(
            le_lfd.FdcLBD(gx16, gy16).create_mat(segments), lbd
        )
        doubles = [
            le_geometry.LineSegment_f64.from_endpoints(*s.start_point(), *s.end_point())
            for s in segments
        ]
        np.testing.assert_array_equal(
            le_lfd.FdcLBD_f64(gx16, gy16).create_mat(doubles),
            le_lfd.FdcLBD_f64(
                gx16.astype(np.float64), gy16.astype(np.float64)
            ).create_mat(doubles),
        )
        lr = le_lfd.FdcGenericLR(floats).create_mat(segments)
        np.testing.assert_array_equal(
            le_lfd.FdcGenericLR(integers).create_mat(segments), lr
        )
        creator = le_lfd.FdcGenericLR(floats)
        creator.set_data(integers)
        np.testing.assert_array_equal(creator.create_mat(segments), lr)

    def test_an_array_with_three_channels_is_refused(self) -> None:
        colour = np.zeros((10, 10, 3), dtype=np.float32)
        with pytest.raises(ValueError, match="one channel"):
            le_lfd.FdcLBD(colour, colour)


# ============================================================================
# BruteForceLBD matcher tests
# ============================================================================


class TestBruteForceLBD:
    """Test brute force LBD matcher bindings."""

    def test_default_construction(self) -> None:
        matcher = le_lfd.BruteForceLBD()
        assert matcher is not None

    def test_train_and_best(self, lines_image_u8: np.ndarray) -> None:
        segments, gx, gy = _detect_and_get_gradients(lines_image_u8)
        if len(segments) < 2:
            pytest.skip("Not enough segments for matching")

        creator = le_lfd.FdcLBD(gx, gy)
        descs = creator.create_list(segments)

        # Self-match: best match distances should be zero (or NaN for degenerate
        # descriptors). Some descriptors may be identical across different segments,
        # so we only check distance, not index equality.
        matcher = le_lfd.BruteForceLBD()
        matcher.train(descs, descs)
        best = matcher.best()
        assert len(best) == len(descs)
        for m in best:
            assert isinstance(m, le_lfd.DescriptorMatch)
            if not np.isnan(m.distance):
                assert m.distance < 1e-6

    def test_knn(self, square_image_u8: np.ndarray) -> None:
        segments, gx, gy = _detect_and_get_gradients(square_image_u8)
        if len(segments) < 3:
            pytest.skip("Not enough segments for kNN")

        creator = le_lfd.FdcLBD(gx, gy)
        descs = creator.create_list(segments)

        matcher = le_lfd.BruteForceLBD()
        matcher.train(descs, descs)
        knn_matches = matcher.knn(2)
        assert len(knn_matches) > 0

    def test_static_match_best(self, square_image_u8: np.ndarray) -> None:
        segments, gx, gy = _detect_and_get_gradients(square_image_u8)
        if len(segments) < 2:
            pytest.skip("Not enough segments")

        creator = le_lfd.FdcLBD(gx, gy)
        descs = creator.create_list(segments)

        best = le_lfd.BruteForceLBD.match_best(descs, descs)
        assert len(best) == len(descs)


# ============================================================================
# BruteForceLR matcher tests
# ============================================================================


class TestBruteForceLR:
    """Test brute force LR matcher bindings."""

    def test_default_construction(self) -> None:
        matcher = le_lfd.BruteForceLR()
        assert matcher is not None

    def test_train_and_best(self, square_image_u8: np.ndarray) -> None:
        segments, gx, gy = _detect_and_get_gradients(square_image_u8)
        if len(segments) < 2:
            pytest.skip("Not enough segments")

        img_f = square_image_u8.astype(np.float32) / 255.0
        data = {"gx": gx, "gy": gy, "img": img_f}
        creator = le_lfd.FdcGenericLR(data)
        descs = creator.create_list(segments)

        matcher = le_lfd.BruteForceLR()
        matcher.train(descs, descs)
        best = matcher.best()
        assert len(best) == len(descs)


# ============================================================================
# GlobalRotationFilter tests
# ============================================================================


class TestGlobalRotationFilter:
    """Test GlobalRotationFilter bindings."""

    def test_default_construction(self) -> None:
        f = le_lfd.GlobalRotationFilter()
        assert f is not None

    def test_train_and_filter(self, lines_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdCC()
        det.detect(lines_image_u8)
        segments = det.line_segments()
        if len(segments) < 2:
            pytest.skip("Not enough segments for filter test")

        grf = le_lfd.GlobalRotationFilter()
        grf.train(segments, segments)

        # At least some pairs should pass the filter
        passed = 0
        for i in range(min(len(segments), 5)):
            for j in range(min(len(segments), 5)):
                if not grf.filter(i, j):
                    passed += 1
        assert passed > 0

    def test_create_matches(self, lines_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdCC()
        det.detect(lines_image_u8)
        segments = det.line_segments()
        if len(segments) < 2:
            pytest.skip("Not enough segments")

        grf = le_lfd.GlobalRotationFilter()
        grf.train(segments, segments)
        matches = grf.create_matches(len(segments), len(segments))
        assert len(matches) > 0
        assert all(isinstance(m, le_lfd.FeatureMatch) for m in matches)

    def test_create_matches_with_masks(self, lines_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdCC()
        det.detect(lines_image_u8)
        segments = det.line_segments()
        if len(segments) < 2:
            pytest.skip("Not enough segments")

        grf = le_lfd.GlobalRotationFilter()
        grf.train(segments, segments)
        result = grf.create_matches_with_masks(len(segments), len(segments))
        assert len(result) == 3
        matches, lm, rm = result
        assert len(matches) > 0
        assert len(lm) == len(segments)
        assert len(rm) == len(segments)

    def test_filter_list(self, lines_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdCC()
        det.detect(lines_image_u8)
        segments = det.line_segments()
        if len(segments) < 2:
            pytest.skip("Not enough segments")

        grf = le_lfd.GlobalRotationFilter()
        grf.train(segments, segments)
        matches = grf.create_matches(len(segments), len(segments))
        filtered = grf.filter_list(matches)
        assert len(filtered) == len(matches)


# ============================================================================
# StereoLineFilter tests
# ============================================================================
# PairwiseLineMatcher
# ============================================================================


class TestPairwiseLineMatcher:
    """Test PairwiseLineMatcher bindings."""

    def test_a_picture_matched_with_itself_pairs_each_line_with_itself(
        self, lines_image_u8: np.ndarray
    ) -> None:
        segments, gx, gy = _detect_and_get_gradients(lines_image_u8)
        descriptors = le_lfd.FdcLBD(gx, gy).create_list(segments)
        candidates = [le_lfd.DescriptorMatch(i, i, 0.0) for i in range(len(segments))]

        found = le_lfd.PairwiseLineMatcher().match(
            segments, segments, descriptors, descriptors, candidates
        )

        assert len(found) >= 2
        assert all(match.query_idx == match.match_idx for match in found)

    def test_a_candidate_of_no_line_is_refused(
        self, lines_image_u8: np.ndarray
    ) -> None:
        segments, gx, gy = _detect_and_get_gradients(lines_image_u8)
        descriptors = le_lfd.FdcLBD(gx, gy).create_list(segments)

        with pytest.raises(IndexError):
            le_lfd.PairwiseLineMatcher().match(
                segments,
                segments,
                descriptors,
                descriptors,
                [le_lfd.DescriptorMatch(len(segments), 0, 0.0)],
            )


# ============================================================================


class TestStereoLineFilter:
    """Test StereoLineFilter bindings."""

    def test_construction(self) -> None:
        f = le_lfd.StereoLineFilter(height=480)
        assert f is not None

    def test_construction_with_params(self) -> None:
        f = le_lfd.StereoLineFilter(
            height=480, max_dis_px=5000.0, angle_th=30.0, min_y_overlap=0.3
        )
        assert f is not None

    def test_train_and_filter(self, lines_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdCC()
        det.detect(lines_image_u8)
        segments = det.line_segments()
        if len(segments) < 2:
            pytest.skip("Not enough segments")

        h = lines_image_u8.shape[0]
        slf = le_lfd.StereoLineFilter(height=h)
        slf.train(segments, segments)

        # Check that filter works for some pairs
        passed = 0
        for i in range(min(len(segments), 5)):
            for j in range(min(len(segments), 5)):
                if not slf.filter(i, j):
                    passed += 1
        assert passed > 0

    def test_create_matches(self, lines_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdCC()
        det.detect(lines_image_u8)
        segments = det.line_segments()
        if len(segments) < 2:
            pytest.skip("Not enough segments")

        h = lines_image_u8.shape[0]
        slf = le_lfd.StereoLineFilter(height=h)
        slf.train(segments, segments)
        matches = slf.create_matches(len(segments), len(segments))
        assert isinstance(matches, list)


# ============================================================================
# Filtered matching tests (integration)
# ============================================================================


class TestFilteredMatching:
    """Test combined filter + matcher workflow."""

    def test_brute_force_with_global_rotation_filter(
        self, lines_image_u8: np.ndarray
    ) -> None:
        det = le_lsd.LsdCC()
        det.detect(lines_image_u8)
        segments = det.line_segments()
        if len(segments) < 2:
            pytest.skip("Not enough segments")

        img_f = lines_image_u8.astype(np.float32) / 255.0
        gx = _sobel_x(img_f)
        gy = _sobel_y(img_f)

        creator = le_lfd.FdcLBD(gx, gy)
        descs = creator.create_list(segments)

        grf = le_lfd.GlobalRotationFilter()
        grf.train(segments, segments)

        matcher = le_lfd.BruteForceLBD()
        matcher.train_filtered(descs, descs, grf)
        best = matcher.best()
        assert len(best) > 0

    def test_brute_force_with_stereo_filter(self, lines_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdCC()
        det.detect(lines_image_u8)
        segments = det.line_segments()
        if len(segments) < 2:
            pytest.skip("Not enough segments")

        img_f = lines_image_u8.astype(np.float32) / 255.0
        gx = _sobel_x(img_f)
        gy = _sobel_y(img_f)

        creator = le_lfd.FdcLBD(gx, gy)
        descs = creator.create_list(segments)

        h = lines_image_u8.shape[0]
        slf = le_lfd.StereoLineFilter(height=h)
        slf.train(segments, segments)

        matcher = le_lfd.BruteForceLBD()
        matcher.train_filtered_stereo(descs, descs, slf)
        best = matcher.best()
        assert len(best) > 0


# ============================================================================
# Double precision (f64) preset tests
# ============================================================================


class TestF64Preset:
    """Test double-precision preset types."""

    def test_feature_match_f64(self) -> None:
        m = le_lfd.FeatureMatch_f64(query_idx=1, match_idx=2)
        assert m.query_idx == 1

    def test_descriptor_match_f64(self) -> None:
        m = le_lfd.DescriptorMatch_f64(query_idx=0, match_idx=1, distance=1.0)
        assert abs(m.distance - 1.0) < 1e-12

    def test_fdlbd_f64(self) -> None:
        arr = np.random.randn(1, 72).astype(np.float64)
        d = le_lfd.FdLBD_f64(arr)
        assert "LBD" in d.name()

    def test_fdc_lbd_f64(self) -> None:
        img = np.zeros((100, 100), dtype=np.uint8)
        img[30:70, 30:70] = 255
        img_f = img.astype(np.float64) / 255.0
        gx = _sobel_x(img_f).astype(np.float64)
        gy = _sobel_y(img_f).astype(np.float64)

        det = le_lsd.LsdCC_f64()
        det.detect(img)
        segments = det.line_segments()
        if len(segments) < 1:
            pytest.skip("No segments")

        creator = le_lfd.FdcLBD_f64(gx, gy)
        descs = creator.create_list(segments)
        assert len(descs) == len(segments)

    def test_global_rotation_filter_f64(self) -> None:
        f = le_lfd.GlobalRotationFilter_f64()
        assert f is not None

    def test_brute_force_lbd_f64(self) -> None:
        matcher = le_lfd.BruteForceLBD_f64()
        assert matcher is not None


# ============================================================================
# Entry point
# ============================================================================


# ============================================================================
# Line graph matching
# ============================================================================


def _view(end_points: np.ndarray, suffix: str = "") -> tuple[list, object]:
    """Segments from (N, 4) end points and their graph."""
    segment_type = getattr(le_lfd, f"LineSegment{suffix}")
    segments = [segment_type.from_endpoints(*map(float, p)) for p in end_points]
    return segments, getattr(le_lsd, f"LineGraphBuilder{suffix}")().build(segments)


def _random_end_points(count: int, seed: int) -> np.ndarray:
    """(N, 4) end points of segments of 16 to 40 pixels."""
    rng = np.random.default_rng(seed)
    start = rng.uniform(0, 200, (count, 2))
    angle = rng.uniform(0, 2 * np.pi, count)
    length = rng.uniform(16, 40, count)
    end = start + length[:, None] * np.stack([np.cos(angle), np.sin(angle)], axis=1)
    return np.hstack([start, end])


def _painted_image(shift: int) -> np.ndarray:
    """Rectangles of different gray levels on black, moved right and down."""
    rng = np.random.default_rng(5)
    img = np.zeros((240, 320), dtype=np.uint8)
    for row in range(3):
        for col in range(4):
            y, x = 20 + 70 * row + shift, 20 + 70 * col + shift
            height, width = rng.integers(25, 50, 2)
            img[y : y + height, x : x + width] = rng.integers(80, 250)
    return img


class TestLineGraphMatcher:
    """Test the line graph descriptor and matcher."""

    @pytest.mark.parametrize("suffix", ["", "_f64"])
    def test_matches_shifted_segments(self, suffix: str) -> None:
        end_points = _random_end_points(40, 3)
        order = np.random.default_rng(4).permutation(len(end_points))
        a, graph_a = _view(end_points, suffix)
        b, graph_b = _view(end_points[order] + [7, -3, 7, -3], suffix)
        rows = np.random.default_rng(6).normal(size=(40, 16))
        rows /= np.linalg.norm(rows, axis=1, keepdims=True)

        matcher = getattr(le_lfd, f"LineGraphMatcher{suffix}")()
        matches = matcher.match(a, graph_a, rows, b, graph_b, rows[order])

        dtype = np.float64 if suffix else np.float32
        assert matches.lines.shape == (40, 2)
        assert matches.lines.dtype == np.int64
        assert matches.line_distances.shape == (40,)
        assert matches.line_distances.dtype == dtype
        assert (np.diff(matches.line_distances) >= 0).all()
        assert matches.line_distances.min() >= 0
        np.testing.assert_array_equal(order[matches.lines[:, 1]], matches.lines[:, 0])
        assert matches.nodes.ndim == 2 and matches.nodes.shape[1] == 2
        assert matches.nodes.dtype == np.int64
        assert matches.node_distances.shape == (len(matches.nodes),)
        assert matches.node_distances.dtype == dtype

        # without appearance the graph descriptors decide
        alone = matcher.match(a, graph_a, None, b, graph_b, None)
        assert len(alone.lines) >= 38
        np.testing.assert_array_equal(order[alone.lines[:, 1]], alone.lines[:, 0])

        # read-only and non-contiguous arrays give the same matches
        frozen = rows.astype(np.float32)
        frozen.setflags(write=False)
        spread = np.repeat(rows[order], 2, axis=1)[:, ::2]
        assert not spread.flags.c_contiguous
        again = matcher.match(a, graph_a, frozen, b, graph_b, spread)
        np.testing.assert_array_equal(again.lines, matches.lines)

    @pytest.mark.parametrize("suffix", ["", "_f64"])
    def test_takes_points_both_images_show(self, suffix: str) -> None:
        # the same group of segments twice, which only points tell apart
        group = _random_end_points(30, 3)
        end_points = np.concatenate([group, group + [600, 0, 600, 0]])
        order = np.random.default_rng(4).permutation(len(end_points))
        shift = np.array([7, -3, 7, -3])
        a, graph_a = _view(end_points, suffix)
        b, graph_b = _view(end_points[order] + shift, suffix)
        rows = np.full((len(end_points), 8), np.sqrt(0.125))
        points_a = (end_points[:, :2] + end_points[:, 2:]) / 2
        points_b = points_a + shift[:2]

        matcher = getattr(le_lfd, f"LineGraphMatcher{suffix}")()
        images = (a, graph_a, rows, b, graph_b, rows)
        matches = matcher.match(*images, points_a, points_b)
        assert len(matches.lines) >= 58
        np.testing.assert_array_equal(order[matches.lines[:, 1]], matches.lines[:, 0])
        views = matcher.match_views(
            matcher.prepare(a, graph_a, rows),
            matcher.prepare(b, graph_b, rows),
            points_a=points_a,
            points_b=points_b,
        )
        np.testing.assert_array_equal(views.lines, matches.lines)

        empty = np.empty((0, 2))
        np.testing.assert_array_equal(
            matcher.match(*images, empty, empty).lines, matcher.match(*images).lines
        )
        for bad in (
            (points_a, None),
            (points_a, points_b[:5]),
            (points_a[:, :1], points_b[:, :1]),
            (points_a.astype(np.int64), points_b),
        ):
            with pytest.raises(ValueError):
                matcher.match(*images, *bad)

    def test_matches_junctions_of_a_shifted_image(self) -> None:
        views = []
        for shift in (0, 9):
            img = _painted_image(shift)
            det = le_lsd.LsdEL()
            det.detect(img)
            segments = det.line_segments()
            graph = le_lsd.LineGraphBuilder().build(det)
            directed = le_lfd.directed_segments(segments, graph)
            assert len(directed) == len(segments)
            gray = img.astype(np.float32) / 255.0
            lbd = le_lfd.FdcLBD(_sobel_x(gray), _sobel_y(gray))
            views.append((segments, graph, lbd.create_mat(directed)))

        (a, graph_a, rows_a), (b, graph_b, rows_b) = views
        matches = le_lfd.LineGraphMatcher().match(
            a, graph_a, rows_a, b, graph_b, rows_b
        )

        assert len(matches.lines) > 30
        centers_a = np.array([s.center_point() for s in a])
        centers_b = np.array([s.center_point() for s in b])
        moved = centers_b[matches.lines[:, 1]] - centers_a[matches.lines[:, 0]]
        assert (np.linalg.norm(moved - 9, axis=1) < 3).mean() > 0.95
        assert len(matches.nodes) > 20
        moved = (
            graph_b.node_positions[matches.nodes[:, 1]]
            - graph_a.node_positions[matches.nodes[:, 0]]
        )
        assert (np.linalg.norm(moved - 9, axis=1) < 3).mean() > 0.95

    @pytest.mark.parametrize("suffix", ["", "_f64"])
    def test_matches_prepared_views(self, suffix: str) -> None:
        end_points = _random_end_points(40, 13)
        rows = np.random.default_rng(14).normal(size=(40, 16))
        rows /= np.linalg.norm(rows, axis=1, keepdims=True)
        matcher = getattr(le_lfd, f"LineGraphMatcher{suffix}")()

        first = _view(end_points, suffix)
        prepared = matcher.prepare(*first, rows)
        assert type(prepared).__name__ == f"LineGraphView{suffix}"
        for seed in (15, 16):
            order = np.random.default_rng(seed).permutation(len(end_points))
            second = _view(end_points[order] + [seed, -3, seed, -3], suffix)
            direct = matcher.match(*first, rows, *second, rows[order])
            views = matcher.match_views(prepared, matcher.prepare(*second, rows[order]))
            assert len(direct.lines) == 40
            np.testing.assert_array_equal(views.lines, direct.lines)
            np.testing.assert_array_equal(views.line_distances, direct.line_distances)
            np.testing.assert_array_equal(views.nodes, direct.nodes)

        # without appearance on both sides, and never on one side only
        alone = matcher.prepare(*first, None)
        assert len(matcher.match_views(alone, alone).lines) == 40
        with pytest.raises(ValueError):
            matcher.match_views(prepared, alone)
        with pytest.raises(ValueError):
            matcher.prepare(*first, rows[:4])
        options = getattr(le_lfd, f"LineGraphMatcherOptions{suffix}")()
        options.neighbors = 3
        with pytest.raises(ValueError):
            getattr(le_lfd, f"LineGraphMatcher{suffix}")(options).match_views(
                prepared, prepared
            )

    def test_directed_segments_follow_the_edges(self) -> None:
        det = le_lsd.LsdEL()
        det.detect(_painted_image(0))
        segments = det.line_segments()
        graph = le_lsd.LineGraphBuilder().build(det)
        directed = le_lfd.directed_segments(segments, graph)
        assert graph.edge_reversed.any()
        for segment, turned, swapped in zip(segments, directed, graph.edge_reversed):
            expected = segment.end_point() if swapped else segment.start_point()
            assert turned.start_point() == expected

    @pytest.mark.parametrize("suffix", ["", "_f64"])
    def test_descriptor_rows(self, suffix: str) -> None:
        segments, graph = _view(_random_end_points(20, 8), suffix)
        descriptor = getattr(le_lfd, f"LineGraphDescriptor{suffix}")()
        rows = descriptor.compute(segments, graph)
        assert descriptor.size() == 192
        assert rows.shape == (20, 192)
        assert rows.dtype == np.float32
        np.testing.assert_allclose(np.linalg.norm(rows, axis=1), 1, atol=1e-5)

        options = getattr(le_lfd, f"LineGraphDescriptorOptions{suffix}")()
        options.rings = 1
        small = getattr(le_lfd, f"LineGraphDescriptor{suffix}")(options)
        empty, no_graph = _view(np.zeros((0, 4)), suffix)
        assert small.compute(empty, no_graph).shape == (0, 64)

    def test_options_and_empty_views(self) -> None:
        options = le_lfd.LineGraphMatcherOptions()
        assert options.candidates == 20
        assert options.min_common == 2
        options.context.radius = 50
        assert options.context.radius == 50

        segments, graph = _view(np.zeros((0, 4)))
        matches = le_lfd.LineGraphMatcher(options).match(
            segments, graph, None, segments, graph, None
        )
        assert matches.lines.shape == matches.nodes.shape == (0, 2)
        assert matches.line_distances.shape == matches.node_distances.shape == (0,)

    def test_failed_conversion_keeps_its_error(self) -> None:
        segments, graph = _view(_random_end_points(2, 9))
        rows = np.full((2, 8), 1e300)
        with warnings.catch_warnings():
            warnings.simplefilter("error")
            with pytest.raises(RuntimeWarning, match="overflow"):
                le_lfd.LineGraphMatcher().match(
                    segments, graph, rows, segments, graph, rows
                )

    def test_errors_are_value_errors(self) -> None:
        segments, graph = _view(_random_end_points(5, 9))
        _, other = _view(_random_end_points(4, 10))
        rows = np.ones((5, 8), dtype=np.float32)
        matcher = le_lfd.LineGraphMatcher()
        for appearance_a, appearance_b in [
            (rows[:4], rows),
            (rows[:0], rows[:0]),
            (rows[0], rows),
            (rows.astype(np.int32), rows),
            (rows, rows[:, :4]),
            (rows, None),
        ]:
            with pytest.raises(ValueError):
                matcher.match(
                    segments, graph, appearance_a, segments, graph, appearance_b
                )
        with pytest.raises(ValueError):
            matcher.match(segments, other, rows, segments, graph, rows)
        with pytest.raises(ValueError):
            le_lfd.directed_segments(segments, other)
        with pytest.raises(ValueError):
            le_lfd.LineGraphDescriptor().compute(segments, other)
        options = le_lfd.LineGraphMatcherOptions()
        options.temperature = 0
        with pytest.raises(ValueError):
            le_lfd.LineGraphMatcher(options)


if __name__ == "__main__":
    import sys

    import pytest

    # Propagate pytest's exit status: py_test runs this file as a script and
    # passes only when the script exits 0.
    sys.exit(pytest.main([__file__, "-v", "-p", "no:cacheprovider"]))
