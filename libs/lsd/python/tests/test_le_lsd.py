"""Integration tests for the le_lsd Python extension module.

Tests cover:
  - Module import and core types
  - Line and LineSegment geometry types
  - LdBase / LsdBase abstract interfaces
  - Concrete detectors (CC, CP, Burns, FBW, EL, EP, HoughP); the FGioi and
    EDLZ wrappers around third-party code are tested in test_le_lsd_contrib.py
  - Multi-preset support (float default, double _f64)
  - DataDescriptorEntry properties
  - Flag constants
  - The line graph and its junction constraints
"""

from __future__ import annotations

import math
import os
import re
import subprocess
import sys
import threading
import time
from collections.abc import Callable
from typing import Any

import numpy as np
import pytest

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


# ============================================================================
# Module-level tests
# ============================================================================


class TestModuleImport:
    """Test that the module and its core types are importable."""

    def test_import_module(self) -> None:
        assert hasattr(le_lsd, "LsdCC")
        assert hasattr(le_lsd, "LsdBurns")
        # Detectors wrapping non-MIT third-party code live in le_lsd_contrib.
        assert not hasattr(le_lsd, "LsdFGioi")
        assert not hasattr(le_lsd, "LsdEDLZ")

    def test_core_types(self) -> None:
        assert hasattr(le_lsd, "Line")
        assert hasattr(le_lsd, "LineSegment")
        assert hasattr(le_lsd, "DataDescriptorEntry")

    def test_flag_constants(self) -> None:
        assert le_lsd.CC_FIND_NEAR_COMPLEX == 1
        assert le_lsd.CC_CORNER_RULE == 2
        assert le_lsd.CC_ADD_THICK_PIXELS == 4
        assert le_lsd.BURNS_NMS == 1
        assert le_lsd.FBW_NMS == 1
        assert le_lsd.FBW_PATAN == 2
        assert le_lsd.EL_USE_NFA == 1
        assert le_lsd.EL_USE_PRECISE_SPE == 2
        assert le_lsd.EP_USE_PRECISE_SPE == 2

    def test_f64_preset_exists(self) -> None:
        assert hasattr(le_lsd, "LsdCC_f64")
        assert hasattr(le_lsd, "Line_f64")
        assert hasattr(le_lsd, "LineSegment_f64")
        assert hasattr(le_lsd, "LsdBase_f64")


# ============================================================================
# DataDescriptorEntry tests
# ============================================================================


class TestDataDescriptorEntry:
    """Test DataDescriptorEntry struct bindings."""

    def test_default_construction(self) -> None:
        entry = le_lsd.DataDescriptorEntry()
        assert entry.name == ""
        assert entry.description == ""

    def test_parametrized_construction(self) -> None:
        entry = le_lsd.DataDescriptorEntry("gradient", "Gradient magnitude map")
        assert entry.name == "gradient"
        assert entry.description == "Gradient magnitude map"

    def test_readwrite(self) -> None:
        entry = le_lsd.DataDescriptorEntry()
        entry.name = "edge_map"
        entry.description = "Binary edge map"
        assert entry.name == "edge_map"
        assert entry.description == "Binary edge map"

    def test_repr(self) -> None:
        entry = le_lsd.DataDescriptorEntry("test", "test desc")
        r = repr(entry)
        assert "DataDescriptorEntry" in r
        assert "test" in r


# ============================================================================
# Line geometry tests
# ============================================================================


class TestLine:
    """Test Line<float> geometry bindings."""

    def test_default_construction(self) -> None:
        line = le_lsd.Line()
        assert line.normal_x == 0.0
        assert line.normal_y == 0.0
        assert line.origin_dist == 0.0
        assert line.empty()
        assert not line.valid()

    def test_parametrized_construction(self) -> None:
        line = le_lsd.Line(1.0, 0.0, 5.0)
        assert line.normal_x == pytest.approx(1.0)
        assert line.normal_y == pytest.approx(0.0)
        assert line.origin_dist == pytest.approx(5.0)
        assert line.valid()
        assert not line.empty()

    def test_unit_normal(self) -> None:
        line = le_lsd.Line(0.0, 1.0, 3.0)
        assert line.valid()
        assert line.normal_angle == pytest.approx(math.pi / 2, abs=0.01)

    def test_distance(self) -> None:
        # Line: x = 5
        line = le_lsd.Line(1.0, 0.0, 5.0)
        d = line.distance(7.0, 0.0)
        assert d == pytest.approx(2.0)

    def test_repr(self) -> None:
        line = le_lsd.Line(1.0, 0.0, 5.0)
        r = repr(line)
        assert "Line" in r
        assert "nx=" in r

    def test_f64_variant(self) -> None:
        line = le_lsd.Line_f64(1.0, 0.0, 5.0)
        assert line.normal_x == pytest.approx(1.0)
        assert line.valid()


# ============================================================================
# LineSegment geometry tests
# ============================================================================


class TestLineSegment:
    """Test LineSegment<float> geometry bindings."""

    def test_default_construction(self) -> None:
        seg = le_lsd.LineSegment()
        assert seg.length == pytest.approx(0.0)

    def test_parametrized_construction(self) -> None:
        seg = le_lsd.LineSegment(0.0, 1.0, 5.0, -10.0, 10.0)
        assert seg.normal_x == pytest.approx(0.0)
        assert seg.normal_y == pytest.approx(1.0)
        assert seg.origin_dist == pytest.approx(5.0)
        assert seg.length == pytest.approx(20.0)
        assert seg.octave == 0

    def test_start_end_points(self) -> None:
        seg = le_lsd.LineSegment(0.0, 1.0, 5.0, -10.0, 10.0)
        sp = seg.start_point()
        ep = seg.end_point()
        assert isinstance(sp, tuple)
        assert len(sp) == 2
        assert isinstance(ep, tuple)
        assert len(ep) == 2

    def test_center_point(self) -> None:
        seg = le_lsd.LineSegment(0.0, 1.0, 5.0, -10.0, 10.0)
        cp = seg.center_point()
        assert isinstance(cp, tuple)
        assert len(cp) == 2

    def test_end_points_tuple(self) -> None:
        seg = le_lsd.LineSegment(0.0, 1.0, 5.0, -10.0, 10.0)
        eps = seg.end_points()
        assert isinstance(eps, tuple)
        assert len(eps) == 4

    def test_repr(self) -> None:
        seg = le_lsd.LineSegment(0.0, 1.0, 5.0, -10.0, 10.0)
        r = repr(seg)
        assert "LineSegment" in r
        assert "len=" in r

    def test_inherits_line(self) -> None:
        seg = le_lsd.LineSegment(1.0, 0.0, 3.0, -5.0, 5.0)
        # Should have Line properties
        assert seg.normal_x == pytest.approx(1.0)
        assert seg.valid()
        d = seg.distance(5.0, 0.0)
        assert d == pytest.approx(2.0)

    def test_f64_variant(self) -> None:
        seg = le_lsd.LineSegment_f64(0.0, 1.0, 5.0, -10.0, 10.0)
        assert seg.length == pytest.approx(20.0)


# ============================================================================
# Detector construction tests
# ============================================================================


class TestDetectorConstruction:
    """Test that all detectors can be constructed with defaults."""

    @pytest.mark.parametrize(
        "cls_name",
        [
            "LsdCC",
            "LsdCP",
            "LsdBurns",
            "LsdFBW",
            "LsdEL",
            "LsdEP",
            "LsdHoughP",
        ],
    )
    def test_default_construction(self, cls_name: str) -> None:
        cls = getattr(le_lsd, cls_name)
        det = cls()
        assert det is not None

    @pytest.mark.parametrize(
        "cls_name",
        [
            "LsdCC_f64",
            "LsdCP_f64",
            "LsdBurns_f64",
            "LsdFBW_f64",
            "LsdEL_f64",
            "LsdEP_f64",
            "LsdHoughP_f64",
        ],
    )
    def test_f64_construction(self, cls_name: str) -> None:
        cls = getattr(le_lsd, cls_name)
        det = cls()
        assert det is not None


# ============================================================================
# ValueManager integration tests
# ============================================================================


class TestValueManager:
    """Test ValueManager integration for detectors."""

    def test_lsd_cc_set_value(self) -> None:
        det = le_lsd.LsdCC()
        det.set_int("edge_min_pixels", 20)
        val = det.get_int("edge_min_pixels")
        assert val == 20

    def test_lsd_houghp_set_value(self) -> None:
        det = le_lsd.LsdHoughP()
        det.set_double("hough_rho", 2.0)
        val = det.get_double("hough_rho")
        assert val == pytest.approx(2.0)

    @pytest.mark.parametrize(
        "cls_name",
        [
            "LsdCC",
            "LsdCP",
            "LsdBurns",
            "LsdFBW",
            "LsdEL",
            "LsdEP",
            "LsdHoughP",
        ],
    )
    def test_documented_names_exist(self, cls_name: str) -> None:
        cls = getattr(le_lsd, cls_name)
        documented = re.findall(r"^\s*'(\w+)':", cls.__doc__, flags=re.MULTILINE)
        assert documented, f"the docstring of {cls_name} names no parameter"
        assert set(documented) - set(cls().values()) == set()


# ============================================================================
# Detection tests (default float preset)
# ============================================================================


class TestDetectionDefault:
    """Test line segment detection with default float preset."""

    @pytest.mark.parametrize(
        "cls_name",
        [
            "LsdCC",
            "LsdCP",
            "LsdBurns",
            "LsdFBW",
            "LsdEL",
            "LsdEP",
            "LsdHoughP",
        ],
    )
    def test_detect_returns_segments(
        self, cls_name: str, square_image_u8: np.ndarray
    ) -> None:
        cls = getattr(le_lsd, cls_name)
        det = cls()
        det.detect(square_image_u8)

        segments = det.line_segments()
        assert isinstance(segments, list)
        # Square image should produce at least some line segments
        # (some detectors may find none depending on parameters)

    @pytest.mark.parametrize(
        "cls_name",
        [
            "LsdCC",
            "LsdCP",
            "LsdBurns",
            "LsdFBW",
            "LsdEL",
            "LsdEP",
            "LsdHoughP",
        ],
    )
    def test_detect_end_points(
        self, cls_name: str, square_image_u8: np.ndarray
    ) -> None:
        cls = getattr(le_lsd, cls_name)
        det = cls()
        det.detect(square_image_u8)

        eps = det.end_points()
        assert isinstance(eps, list)

    @pytest.mark.parametrize(
        "cls_name",
        [
            "LsdCC",
            "LsdCP",
            "LsdBurns",
            "LsdFBW",
            "LsdEL",
            "LsdEP",
            "LsdHoughP",
        ],
    )
    def test_detect_lines(self, cls_name: str, square_image_u8: np.ndarray) -> None:
        cls = getattr(le_lsd, cls_name)
        det = cls()
        det.detect(square_image_u8)

        lines = det.lines()
        assert isinstance(lines, list)


class TestDetectionQuality:
    """Test that detectors find reasonable segments on structured images."""

    def test_lsd_cc_finds_segments(self, square_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdCC()
        det.detect(square_image_u8)
        segments = det.line_segments()
        assert len(segments) > 0, "LsdCC should detect segments in a square image"

    def test_segment_properties(self, square_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdCC()
        det.detect(square_image_u8)
        segments = det.line_segments()
        if len(segments) > 0:
            seg = segments[0]
            assert isinstance(seg, le_lsd.LineSegment)
            assert seg.length > 0
            sp = seg.start_point()
            ep = seg.end_point()
            assert isinstance(sp, tuple)
            assert isinstance(ep, tuple)

    def test_endpoint_consistency(self, square_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdCC()
        det.detect(square_image_u8)
        segments = det.line_segments()
        endpoints = det.end_points()
        assert len(segments) == len(endpoints)


# ============================================================================
# Image data tests
# ============================================================================


class TestImageData:
    """Test auxiliary image data access."""

    def test_lsd_cc_image_data_descriptor(self, square_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdCC()
        det.detect(square_image_u8)
        desc = det.image_data_descriptor()
        assert isinstance(desc, list)
        assert len(desc) > 0
        assert isinstance(desc[0], le_lsd.DataDescriptorEntry)
        assert len(desc[0].name) > 0

    def test_lsd_cc_image_data(self, square_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdCC()
        det.detect(square_image_u8)
        data = det.image_data()
        assert isinstance(data, list)
        assert len(data) > 0
        # Each element should be a numpy array (cv::Mat)
        assert data[0].shape[0] > 0


# ============================================================================
# Double precision (f64) preset tests
# ============================================================================


class TestF64Preset:
    """Test double-precision preset detectors."""

    def test_lsd_cc_f64(self, square_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdCC_f64()
        det.detect(square_image_u8)
        segments = det.line_segments()
        assert isinstance(segments, list)
        if len(segments) > 0:
            assert isinstance(segments[0], le_lsd.LineSegment_f64)


# ============================================================================
# Custom parameter tests
# ============================================================================


class TestCustomParams:
    """Test detectors with custom parameters."""

    def test_lsd_cc_custom(self, square_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdCC(
            th_low=0.01, th_high=0.03, min_pix=5, max_gap=1, err_dist=3.0
        )
        det.detect(square_image_u8)
        segments = det.line_segments()
        assert isinstance(segments, list)

    def test_lsd_burns_custom(self, square_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdBurns(th_low=0.01, th_high=0.03, min_pix=3, part_num=16)
        det.detect(square_image_u8)
        segments = det.line_segments()
        assert isinstance(segments, list)

    def test_lsd_houghp_custom(self, square_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdHoughP(
            th_low=0.01, th_high=0.03, vote_threshold=50, min_length=5.0, max_gap=5.0
        )
        det.detect(square_image_u8)
        segments = det.line_segments()
        assert isinstance(segments, list)

    def test_lsd_el_custom(self, square_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdEL(th_low=0.01, th_high=0.03, min_pix=5, dist=3.0, min_len=3)
        det.detect(square_image_u8)
        segments = det.line_segments()
        assert isinstance(segments, list)

    def test_lsd_ep_custom(self, square_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdEP(th_low=0.01, th_high=0.03, min_pix=5, dist=3.0, min_len=3)
        det.detect(square_image_u8)
        segments = det.line_segments()
        assert isinstance(segments, list)

    def test_lsd_cc_with_flags(self, square_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdCC(flags=le_lsd.CC_CORNER_RULE)
        det.detect(square_image_u8)
        segments = det.line_segments()
        assert isinstance(segments, list)

    def test_lsd_fbw_with_flags(self, square_image_u8: np.ndarray) -> None:
        det = le_lsd.LsdFBW(flags=le_lsd.FBW_NMS)
        det.detect(square_image_u8)
        segments = det.line_segments()
        assert isinstance(segments, list)


# ============================================================================
# Line graph
# ============================================================================


class TestLineGraph:
    """Test the graph of a detection and its junction constraints."""

    CORNERS = np.array([[29.5, 29.5], [69.5, 29.5], [69.5, 69.5], [29.5, 69.5]])

    @pytest.mark.parametrize("suffix", ["", "_f64"])
    def test_square_has_four_corners(
        self, square_image_u8: np.ndarray, suffix: str
    ) -> None:
        det = getattr(le_lsd, f"LsdEL{suffix}")()
        det.detect(square_image_u8)
        graph = getattr(le_lsd, f"LineGraphBuilder{suffix}")().build(det)
        dtype = np.float64 if suffix else np.float32

        junctions = graph.constraints()
        assert len(junctions) == 4
        assert junctions.positions.shape == (4, 2)
        assert junctions.positions.dtype == dtype
        distances = np.linalg.norm(
            junctions.positions[:, None] - self.CORNERS[None], axis=2
        )
        assert distances.min(axis=0).max() < 1
        assert not junctions.occlusions.any()

        # the arrays of the export fit each other
        np.testing.assert_array_equal(junctions.offsets, [0, 2, 4, 6, 8])
        assert junctions.lines.shape == junctions.roles.shape == (8,)
        assert junctions.covariances.shape == (4, 2, 2)
        assert (np.linalg.eigvalsh(junctions.covariances) > 0).all()
        np.testing.assert_array_equal(
            graph.node_positions[junctions.nodes], junctions.positions
        )

        # a closed outline: one edge ends where the next starts
        ends = {int(le_lsd.LineNodeRole.Start), int(le_lsd.LineNodeRole.End)}
        for j in range(4):
            roles = junctions.roles[junctions.offsets[j] : junctions.offsets[j + 1]]
            assert set(roles.tolist()) == ends

    def test_graph_arrays_describe_every_segment(
        self, square_image_u8: np.ndarray
    ) -> None:
        det = le_lsd.LsdEL()
        det.detect(square_image_u8)
        segments = det.line_segments()
        graph = le_lsd.LineGraphBuilder().build(det)

        assert graph.num_edges == len(segments)
        assert graph.edge_nodes.shape == (graph.num_edges, 2)
        assert graph.edge_nodes.max() < graph.num_nodes
        assert (graph.edge_chains >= 0).all()
        assert (graph.edge_contrasts > 0).all()
        for i, segment in enumerate(segments):
            start = segment.start_point()
            node = graph.edge_nodes[i, 1 if graph.edge_reversed[i] else 0]
            assert math.dist(graph.node_positions[node], start) < 6
        assert graph.node_offsets[0] == 0
        assert graph.node_offsets[-1] == len(graph.incidence_lines)
        assert graph.node_types.shape == graph.node_validated.shape
        assert graph.node_log_nfas[graph.node_validated].min() > 0
        assert np.abs(graph.incidence_distances).max() <= 1
        assert not graph.edge_occluders.any()
        assert not graph.edge_contrast_reversals.any()

    @pytest.mark.parametrize("name", ["LsdCC", "LsdCP", "LsdBurns", "LsdFBW", "LsdEP"])
    def test_other_detectors_build_a_graph(
        self, square_image_u8: np.ndarray, name: str
    ) -> None:
        det = getattr(le_lsd, name)()
        det.detect(square_image_u8)
        graph = le_lsd.LineGraphBuilder().build(det)
        assert graph.num_edges == len(det.line_segments()) > 0
        # only a detector with support ranges knows the chains
        known = name in ("LsdCC", "LsdCP", "LsdEP")
        assert ((graph.edge_chains >= 0) == known).all()

    def test_segments_with_gradients_are_validated(
        self, square_image_u8: np.ndarray
    ) -> None:
        det = le_lsd.LsdEL()
        det.detect(square_image_u8)
        segments = det.line_segments()
        gx, gy = det.image_data_by_name("gx"), det.image_data_by_name("gy")
        builder = le_lsd.LineGraphBuilder()
        assert len(builder.build(segments, gx, gy).constraints()) == 4
        # swapped gradients point along the edges, not across them
        assert len(builder.build(segments, gy, gx).constraints()) == 0

    def test_segments_alone_are_not_validated(self) -> None:
        segments = [
            le_lsd.LineSegment.from_endpoints(10, 50, 90, 50),
            le_lsd.LineSegment.from_endpoints(50, 51, 50, 90),
        ]
        graph = le_lsd.LineGraphBuilder().build(segments)
        assert len(graph.constraints()) == 0
        junctions = graph.constraints(validated_only=False)
        assert junctions.types.tolist() == [int(le_lsd.LineNodeType.T)]
        assert junctions.occlusions.tolist() == [True]
        assert junctions.lines.tolist() == [0, 1]
        assert junctions.roles[0] == int(le_lsd.LineNodeRole.Through)

    def test_options_reach_the_builder(self) -> None:
        segments = [
            le_lsd.LineSegment.from_endpoints(10, 50, 42, 50),
            le_lsd.LineSegment.from_endpoints(50, 58, 50, 90),
        ]
        options = le_lsd.LineGraphOptions()
        assert (
            len(le_lsd.LineGraphBuilder(options).build(segments).constraints(False))
            == 0
        )
        options.max_gap = 10
        assert (
            len(le_lsd.LineGraphBuilder(options).build(segments).constraints(False))
            == 1
        )
        options.common_std = -1
        with pytest.raises(ValueError, match="common_std"):
            le_lsd.LineGraphBuilder(options)


# ============================================================================
# Arrays
# ============================================================================


DETECTORS = ["LsdCC", "LsdCP", "LsdBurns", "LsdFBW", "LsdEL", "LsdEP", "LsdHoughP"]


def _segment_rows(segments: list[Any]) -> list[list[float]]:
    """Read the numbers of every segment one by one.

    :param segments: The segments of a detection.
    :return: x1, y1, x2, y2, normal_x, normal_y of each segment.
    """
    return [
        [*s.start_point(), *s.end_point(), s.normal_x, s.normal_y] for s in segments
    ]


class TestArrays:
    """Results of a detection arrive as arrays."""

    @pytest.mark.parametrize(
        "suffix, dtype", [("", np.float32), ("_f64", np.float64)], ids=["f32", "f64"]
    )
    @pytest.mark.parametrize("name", DETECTORS)
    def test_line_segments_array_matches_segments(
        self, name: str, suffix: str, dtype: type, square_image_u8: np.ndarray
    ) -> None:
        detector = getattr(le_lsd, f"{name}{suffix}")()
        empty = detector.line_segments_array()
        assert empty.shape == (0, 6)
        assert empty.dtype == dtype

        if name == "LsdHoughP":
            detector.set_int("hough_vote_th", 20)
        detector.detect(square_image_u8)
        segments = detector.line_segments()
        assert segments
        array = detector.line_segments_array()
        assert array.shape == (len(segments), 6)
        assert array.dtype == dtype
        assert array.flags.c_contiguous
        np.testing.assert_array_equal(array, _segment_rows(segments))

        # the array owns its numbers, the next detection leaves them alone
        kept = array.copy()
        detector.detect(np.zeros_like(square_image_u8))
        assert detector.line_segments_array().shape == (0, 6)
        np.testing.assert_array_equal(array, kept)

    @pytest.mark.parametrize("suffix", ["", "_f64"], ids=["f32", "f64"])
    @pytest.mark.parametrize(
        "name, method",
        [
            ("LsdEL", "segment_map"),
            ("LsdEP", "segment_map"),
            ("LsdEP", "pattern_map"),
            ("LsdCP", "pattern_map"),
        ],
    )
    def test_segment_and_pattern_maps(
        self, name: str, method: str, suffix: str
    ) -> None:
        detector = getattr(le_lsd, f"{name}{suffix}")()
        read_map = getattr(detector, method)
        empty = read_map()
        assert empty.size == 0
        assert empty.dtype == np.int32

        # separate disks: each outline is one closed edge, made of many patterns
        disks = [(50, 50, 30), (170, 60, 40), (110, 150, 35)]
        rows, cols = np.mgrid[0:200, 0:240]
        img = np.zeros(rows.shape, dtype=np.uint8)
        distances = []
        for x, y, radius in disks:
            distance = np.hypot(cols - x, rows - y)
            img[distance <= radius] = 200
            distances.append(np.abs(distance - radius))

        detector.detect(img)
        labels = read_map()
        assert labels.shape == img.shape
        assert labels.dtype == np.int32
        # nothing but the outlines is labeled
        assert (labels[np.min(distances, axis=0) > 1.5] == -1).all()

        count = labels.max() + 1
        np.testing.assert_array_equal(np.unique(labels), np.arange(-1, count))
        per_disk = [set(labels[(d <= 1.5) & (labels >= 0)]) for d in distances]
        # every label belongs to one disk
        assert sum(len(found) for found in per_disk) == count
        if method == "segment_map":
            assert [len(found) for found in per_disk] == [1, 1, 1]
        else:
            assert min(len(found) for found in per_disk) > 1

        if name != "LsdCP":
            assert method not in [e.name for e in detector.image_data_descriptor()]

        detector.detect(np.zeros_like(img))
        nothing = read_map()
        assert nothing.shape == img.shape
        assert (nothing == -1).all()


# ============================================================================
# Threads
# ============================================================================


def _noisy_image() -> np.ndarray:
    """Noise with bright squares, large enough that a detection takes a while."""
    rng = np.random.default_rng(seed=1)
    img = rng.integers(0, 120, size=(1000, 1200), dtype=np.uint8)
    for row in range(50, 950, 150):
        for col in range(50, 1150, 150):
            img[row : row + 100, col : col + 100] += 130
    return img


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


class TestThreads:
    """Detectors leave the interpreter to other Python threads."""

    @pytest.mark.parametrize(
        "name",
        ["LsdCC", "LsdCP", "LsdBurns", "LsdFBW", "LsdEL", "LsdEP", "LsdHoughP"],
    )
    def test_detect_lets_other_threads_run(self, name: str) -> None:
        detector = getattr(le_lsd, name)()
        img = _noisy_image()
        ticks, seconds = _ticks_during(lambda: detector.detect(img))
        # With the global lock held, the other thread gets at most a tick as
        # the call begins and one as it ends.
        assert ticks >= 5, f"{ticks} ticks during {seconds:.3f} s of detect"
        assert detector.line_segments()

    def test_detect_of_the_base_class_lets_other_threads_run(self) -> None:
        detector = le_lsd.LsdCC()
        img = _noisy_image()
        ticks, seconds = _ticks_during(lambda: le_lsd.LsdBase.detect(detector, img))
        assert ticks >= 5, f"{ticks} ticks during {seconds:.3f} s of detect"

    @pytest.mark.parametrize("read", ["by_name", "all"])
    @pytest.mark.parametrize("name", ["LsdEL", "LsdEP", "LsdHoughP"])
    def test_layer_lets_other_threads_run(self, name: str, read: str) -> None:
        detector = getattr(le_lsd, name)()
        # large, so that the direction takes long enough to count the other thread
        # also in a release build
        detector.detect(np.tile(_noisy_image(), (3, 3)))
        # the direction is computed when it is first read, by name or in the list
        calls: dict[str, Callable[[], object]] = {
            "by_name": lambda: detector.image_data_by_name("dir"),
            "all": detector.image_data,
        }
        ticks, seconds = _ticks_during(calls[read])
        assert ticks >= 5, f"{ticks} ticks during {seconds:.3f} s of reading"


# ============================================================================
# The detectors the line analyzer has beside those above, in double precision
# ============================================================================


EDGE_LINKING = ["LsdED_f64", "LsdES_f64"]
FURTHER_DETECTORS = [*EDGE_LINKING, "LsdHough_f64"]


VARIANTS = [
    f"LsdEL{name}_f64"
    for name in (
        "QfstOdd",
        "SqOdd",
        "SqfOdd",
        "SqlgfOdd",
        "QfstEven",
        "SqEven",
        "SqfEven",
        "SqlgfEven",
        "Pclg",
        "Pcsq",
        "Pclsq",
        "Pclsqf",
        "Rmg",
        "Rcmg",
    )
]


def _further(name: str) -> Any:
    """Create a detector that finds lines on the small images of these tests.

    :param name: Name of the class.
    :return: The detector.
    """
    detector = getattr(le_lsd, name)()
    if name == "LsdHough_f64":
        detector.set_int("hough_vote_th", 20)
    return detector


def _square_sides(rows: np.ndarray) -> set[str]:
    """Name the sides of the square of square_image_u8 that a segment runs along.

    :param rows: Segments as rows of x1, y1, x2, y2.
    :return: The sides that have a segment of at least half their length.
    """
    found = set()
    for x1, y1, x2, y2 in rows[:, :4]:
        if math.hypot(x2 - x1, y2 - y1) < 20:
            continue
        for side, first, second, position in [
            ("left", x1, x2, 29.5),
            ("right", x1, x2, 69.5),
            ("top", y1, y2, 29.5),
            ("bottom", y1, y2, 69.5),
        ]:
            if abs(first - position) < 3 and abs(second - position) < 3:
                found.add(side)
    return found


class TestFurtherDetectors:
    """LsdED, LsdES and LsdHough."""

    @pytest.mark.parametrize("name", FURTHER_DETECTORS)
    def test_finds_the_sides_of_a_square(
        self, name: str, square_image_u8: np.ndarray
    ) -> None:
        detector = _further(name)
        assert isinstance(detector, le_lsd.LsdBase_f64)
        detector.detect(square_image_u8)

        rows = detector.line_segments_array()
        assert rows.dtype == np.float64
        assert _square_sides(rows) == {"left", "right", "top", "bottom"}

    @pytest.mark.parametrize("name", [*FURTHER_DETECTORS, *VARIANTS])
    def test_documented_names_exist(self, name: str) -> None:
        cls = getattr(le_lsd, name)
        documented = re.findall(r"^\s*'(\w+)':", cls.__doc__, flags=re.MULTILINE)
        assert documented, f"the docstring of {name} names no parameter"
        assert set(documented) - set(cls().values()) == set()

    @pytest.mark.parametrize("name", EDGE_LINKING)
    def test_segment_map_labels_the_edges(
        self, name: str, square_image_u8: np.ndarray
    ) -> None:
        detector = _further(name)
        assert detector.segment_map().size == 0
        detector.detect(square_image_u8)

        labels = detector.segment_map()
        assert labels.shape == square_image_u8.shape
        assert labels.dtype == np.int32
        assert labels.max() >= 0 and labels.min() == -1

    @pytest.mark.parametrize("name", FURTHER_DETECTORS)
    @pytest.mark.parametrize(
        "image",
        [
            np.zeros((40, 40), dtype=np.float32),
            np.zeros((40, 40), dtype=np.uint16),
            np.zeros((40, 40, 3), dtype=np.uint8),
            np.zeros((0, 0), dtype=np.uint8),
        ],
        ids=["float", "16 bit", "color", "empty"],
    )
    def test_detect_refuses_other_arrays(self, name: str, image: np.ndarray) -> None:
        with pytest.raises(ValueError, match="uint8"):
            getattr(le_lsd, name)().detect(image)

    @pytest.mark.parametrize("name", FURTHER_DETECTORS)
    def test_detect_lets_other_threads_run(self, name: str) -> None:
        detector = getattr(le_lsd, name)()
        img = _noisy_image()
        ticks, seconds = _ticks_during(lambda: detector.detect(img))
        assert ticks >= 5, f"{ticks} ticks during {seconds:.3f} s of detect"
        assert len(detector.line_segments_array())


def _for_variant(name: str, gray: np.ndarray) -> np.ndarray:
    """Give the image in the number of channels a variant reads.

    :param name: Name of the class.
    :param gray: A grayscale image.
    :return: The image, in three channels for the color gradient.
    """
    return np.dstack([gray] * 3) if name == "LsdELRcmg_f64" else gray


class TestVariants:
    """LsdEL with other edge sources than the Sobel gradient."""

    @pytest.mark.parametrize("name", VARIANTS)
    def test_finds_the_sides_of_a_square(
        self, name: str, square_image_u8: np.ndarray
    ) -> None:
        detector = getattr(le_lsd, name)()
        assert isinstance(detector, le_lsd.LsdBase_f64)
        detector.detect(_for_variant(name, square_image_u8))

        rows = detector.line_segments_array()
        assert rows.dtype == np.float64
        assert _square_sides(rows) == {"left", "right", "top", "bottom"}
        labels = detector.segment_map()
        assert labels.shape == square_image_u8.shape
        assert labels.max() >= 0 and labels.min() == -1

    @pytest.mark.parametrize("name", VARIANTS)
    @pytest.mark.parametrize("kind", ["float", "other channels", "empty"])
    def test_detect_refuses_other_arrays(self, name: str, kind: str) -> None:
        channels = 3 if name == "LsdELRcmg_f64" else 1
        shape = (40, 40, channels) if channels == 3 else (40, 40)
        image = {
            "float": np.zeros(shape, dtype=np.float32),
            "other channels": np.zeros((40, 40, 4 - channels), dtype=np.uint8),
            "empty": np.zeros((0, 0), dtype=np.uint8),
        }[kind]
        with pytest.raises(ValueError, match="uint8"):
            getattr(le_lsd, name)().detect(image)

    @pytest.mark.parametrize("name", VARIANTS)
    def test_no_segment_map_before_the_first_detect(self, name: str) -> None:
        labels = getattr(le_lsd, name)().segment_map()
        assert labels.size == 0
        assert labels.dtype == np.int32

    @pytest.mark.parametrize("name", VARIANTS)
    def test_segment_map_of_a_blank_image(self, name: str) -> None:
        detector = getattr(le_lsd, name)()
        blank = _for_variant(name, np.zeros((40, 50), dtype=np.uint8))
        detector.detect(blank)

        labels = detector.segment_map()
        assert labels.shape == (40, 50)
        assert (labels == -1).all()

    @pytest.mark.parametrize("name", ["LsdELRmg_f64", "LsdELRcmg_f64"])
    def test_mask_size_is_bounded(self, name: str) -> None:
        detector = getattr(le_lsd, name)()
        detector.set_int("grad_mask_size", 15)

        for size in (16, 21, 101, 2**31 - 1):
            with pytest.raises(Exception, match="grad_mask_size"):
                detector.set_int("grad_mask_size", size)
            assert detector.get_int("grad_mask_size") == 15

    def test_color_rejection_is_bounded_for_large_masks(
        self, square_image_u8: np.ndarray
    ) -> None:
        detector = le_lsd.LsdELRcmg_f64()
        detector.set_int("grad_mask_size", 15)
        detector.set_int("grad_rejection", 2**31 - 1)

        with pytest.raises(Exception, match="grad_rejection"):
            detector.detect(_for_variant("LsdELRcmg_f64", square_image_u8))

    @pytest.mark.parametrize("name", VARIANTS)
    def test_detect_lets_other_threads_run(self, name: str) -> None:
        detector = getattr(le_lsd, name)()
        img = _for_variant(name, _noisy_image()).copy()
        ticks, seconds = _ticks_during(lambda: detector.detect(img))
        assert ticks >= 5, f"{ticks} ticks during {seconds:.3f} s of detect"
        assert len(detector.line_segments_array())


# ============================================================================
# Extreme parameter values
# ============================================================================

#: Sets every parameter of one detector to extreme values, one at a time, and
#: detects. It names each case before it runs it, so that the parent can tell
#: which one crashed the process or did not return in time.
_SWEEP = """
import resource
import signal
import sys

import numpy as np

import le_lsd

name, start, seconds = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
# A huge allocation fails instead of taking the machine's memory with it, and
# the alarm ends the process even while it is inside C++.
resource.setrlimit(resource.RLIMIT_AS, (6 << 30, 6 << 30))
signal.signal(signal.SIGALRM, signal.SIG_DFL)

# as the analyzer passes them on: 32 bit integers and finite floats
extremes = {
    "int": [-(2**31), -100000, -3, -1, 0, 1, 2, 3, 4, 17, 101, 100000, 100001, 2**31 - 1],
    "float": [-1e30, -100000.0, -1.0, 0.0, 1e-30, 0.5, 1.0, 2.0, 100.0, 100000.0, 1e30],
    "bool": [False, True],
}
image = np.random.default_rng(0).integers(0, 90, (64, 80), dtype=np.uint8)
image[16:48, 20:60] += 150
if name == "LsdELRcmg_f64":
    image = np.dstack([image, image[::-1], image[:, ::-1]]).copy()

values = getattr(le_lsd, name)().values()
cases = [
    (key, value.type_name, extreme)
    for key, value in sorted(values.items())
    for extreme in extremes[value.type_name]
]
for index, (key, kind, extreme) in enumerate(cases[start:], start):
    print(f"{index} {key} {extreme!r}", flush=True)
    signal.alarm(seconds)
    try:
        detector = getattr(le_lsd, name)()
        getattr(detector, f"set_{kind}")(key, extreme)
        detector.detect(image)
        detector.line_segments_array()
        detector.image_data()
    except Exception:
        pass  # refused
    signal.alarm(0)
"""


def _sweep(name: str) -> list[str]:
    """Run the sweep of one detector, going on after each case that fails.

    :param name: Name of the class.
    :return: The cases that crashed or did not return, with the exit code.
    """
    failed: list[str] = []
    start = 0
    environment = {**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)}
    while True:
        run = subprocess.run(
            [sys.executable, "-c", _SWEEP, name, str(start), "10"],
            capture_output=True,
            text=True,
            env=environment,
        )
        if run.returncode == 0:
            return failed
        cases = run.stdout.splitlines()
        assert cases, f"{name} ran no case:\n{run.stderr}"
        failed.append(f"{cases[-1]} (exit {run.returncode})")
        start = int(cases[-1].split()[0]) + 1


class TestExtremeValues:
    """A value is taken or refused: no detector crashes or does not return."""

    @pytest.mark.parametrize("name", [*FURTHER_DETECTORS, *VARIANTS])
    def test_every_value_gives_an_answer(self, name: str) -> None:
        failed = _sweep(name)
        assert not failed, "\n".join(failed)

    @pytest.mark.parametrize("name", ["LsdELPclg_f64", "LsdELPcsq_f64"])
    def test_number_of_scales_is_bounded(self, name: str) -> None:
        detector = getattr(le_lsd, name)()
        for scales in (1, 16):
            detector.set_int("grad_numScales", scales)

        for scales in (-1, 0, 17, 100000):
            with pytest.raises(Exception, match="grad_numScales"):
                detector.set_int("grad_numScales", scales)
            assert detector.get_int("grad_numScales") == 16


if __name__ == "__main__":
    import sys

    import pytest

    # Propagate pytest's exit status: py_test runs this file as a script and
    # passes only when the script exits 0.
    sys.exit(pytest.main([__file__, "-v", "-p", "no:cacheprovider"]))
