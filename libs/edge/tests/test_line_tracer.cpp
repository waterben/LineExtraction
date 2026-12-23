//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_line_tracer.cpp
/// @brief Tests of the tracer that collects the edge pixels along lines, on synthetic edge and direction maps.

#include <edge/line_tracer.hpp>

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <set>
#include <utility>
#include <vector>

using namespace lsfm;

namespace {

/// The maps a trace reads: a binary edge map, a direction map that is -1 where there is no edge, or both.
enum class Kind : std::uint8_t { kBinary, kDirmap, kEdgeAndDirmap };

/// The overloads that trace: of many or one, lines or segments, with or without indexes, and the trimmed ones.
enum class Form : std::uint8_t {
  kLines,
  kSegments,
  kLine,
  kLineNoIndexes,
  kSegment,
  kSegmentNoIndexes,
  kTrimmed,
  kTrimmedNoIndexes
};

constexpr Kind kKinds[] = {Kind::kBinary, Kind::kDirmap, Kind::kEdgeAndDirmap};
constexpr Form kForms[] = {Form::kLines,   Form::kSegments,         Form::kLine,    Form::kLineNoIndexes,
                           Form::kSegment, Form::kSegmentNoIndexes, Form::kTrimmed, Form::kTrimmedNoIndexes};

using Segment = LineSegment<float, Vec2>;
using Segments = std::vector<Segment>;

/// Gradient directions as the non-maximum suppression quantizes them, with y pointing down.
constexpr signed char kUpRight = 1;
constexpr signed char kRight = 2;
constexpr signed char kDown = 4;
constexpr signed char kNoEdge = -1;

constexpr int kRows = 40;
constexpr int kCols = 50;
constexpr int kMinPix = 10;
constexpr int kMaxGap = 3;
constexpr int kSteps = 2;

bool hasIndexes(Form form) {
  return form != Form::kLineNoIndexes && form != Form::kSegmentNoIndexes && form != Form::kTrimmedNoIndexes;
}

/// The edge pixels of a test image and their gradient directions.
struct Maps {
  cv::Mat edge;
  cv::Mat dir;

  Maps(int rows, int cols) : edge(rows, cols, CV_8UC1, cv::Scalar(0)), dir(rows, cols, CV_8SC1, cv::Scalar(kNoEdge)) {}

  void set(int x, int y, signed char direction) {
    edge.at<uchar>(y, x) = 255;
    dir.at<signed char>(y, x) = direction;
  }

  void row(int y, int beg, int end, signed char direction = kDown) {
    for (int x = beg; x < end; ++x) set(x, y, direction);
  }

  void col(int x, int beg, int end, signed char direction = kRight) {
    for (int y = beg; y < end; ++y) set(x, y, direction);
  }
};

/// The single line overloads clear the pixels they take, so each trace gets maps of its own.
Maps copyOf(const Maps& maps) {
  Maps ret(maps.edge.rows, maps.edge.cols);
  maps.edge.copyTo(ret.edge);
  maps.dir.copyTo(ret.dir);
  return ret;
}

struct Trace {
  std::vector<Vec2i> points{};
  IndexVector indexes{};
  EdgeSegmentVector segments{};
};

Segment segment(float x1, float y1, float x2, float y2) { return Segment(Vec2<float>(x1, y1), Vec2<float>(x2, y2)); }

/// Traces the lines with one overload. The single line overloads write into the maps given, the others into a copy.
template <int DM = 8>
Trace trace(Kind kind, Form form, const Segments& lines, const Maps& maps, int min_pix = kMinPix, int steps = kSteps) {
  LineTracer<float, Vec2, Vec2i, DM> tracer(min_pix, kMaxGap, steps);
  cv::Mat map = kind == Kind::kDirmap ? maps.dir : maps.edge;
  Trace result;

  if (form == Form::kLines || form == Form::kSegments) {
    if (form == Form::kLines) {
      Line2Vector<float, Vec2> infinite(lines.begin(), lines.end());
      if (kind == Kind::kBinary) tracer.traceBinary(infinite, map);
      if (kind == Kind::kDirmap) tracer.traceDirmap(infinite, map);
      if (kind == Kind::kEdgeAndDirmap) tracer.traceDirmap(infinite, map, maps.dir);
    } else {
      if (kind == Kind::kBinary) tracer.traceBinary(lines, map);
      if (kind == Kind::kDirmap) tracer.traceDirmap(lines, map);
      if (kind == Kind::kEdgeAndDirmap) tracer.traceDirmap(lines, map, maps.dir);
    }
    result.points = tracer.points();
    result.indexes = tracer.indexes();
    result.segments = tracer.segments();
    return result;
  }

  int id = 0;
  for (const Segment& s : lines) {
    const Line<float, Vec2>& l = s;
    auto& p = result.points;
    auto& i = result.indexes;
    auto& out = result.segments;
    switch (form) {
      case Form::kLine:
        if (kind == Kind::kBinary) tracer.traceBinary(l, map, p, i, out, id);
        if (kind == Kind::kDirmap) tracer.traceDirmap(l, map, p, i, out, id);
        if (kind == Kind::kEdgeAndDirmap) tracer.traceDirmap(l, map, maps.dir, p, i, out, id);
        break;
      case Form::kLineNoIndexes:
        if (kind == Kind::kBinary) tracer.traceBinary(l, map, p, out, id);
        if (kind == Kind::kDirmap) tracer.traceDirmap(l, map, p, out, id);
        if (kind == Kind::kEdgeAndDirmap) tracer.traceDirmap(l, map, maps.dir, p, out, id);
        break;
      case Form::kSegment:
        if (kind == Kind::kBinary) tracer.traceBinary(s, map, p, i, out, id);
        if (kind == Kind::kDirmap) tracer.traceDirmap(s, map, p, i, out, id);
        if (kind == Kind::kEdgeAndDirmap) tracer.traceDirmap(s, map, maps.dir, p, i, out, id);
        break;
      case Form::kSegmentNoIndexes:
        if (kind == Kind::kBinary) tracer.traceBinary(s, map, p, out, id);
        if (kind == Kind::kDirmap) tracer.traceDirmap(s, map, p, out, id);
        if (kind == Kind::kEdgeAndDirmap) tracer.traceDirmap(s, map, maps.dir, p, out, id);
        break;
      case Form::kTrimmed:
        if (kind == Kind::kBinary) tracer.traceBinaryTrimmed(s, map, p, i, out, id);
        if (kind == Kind::kDirmap) tracer.traceDirmapTrimmed(s, map, p, i, out, id);
        if (kind == Kind::kEdgeAndDirmap) tracer.traceDirmapTrimmed(s, map, maps.dir, p, i, out, id);
        break;
      case Form::kTrimmedNoIndexes:
        if (kind == Kind::kBinary) tracer.traceBinaryTrimmed(s, map, p, out, id);
        if (kind == Kind::kDirmap) tracer.traceDirmapTrimmed(s, map, p, out, id);
        if (kind == Kind::kEdgeAndDirmap) tracer.traceDirmapTrimmed(s, map, maps.dir, p, out, id);
        break;
      default:
        break;
    }
    ++id;
  }
  return result;
}

using Pixels = std::set<std::pair<int, int>>;

/// The traced pixels as (x, y). Fails if one was traced twice.
Pixels pixels(const Trace& result) {
  Pixels ret;
  for (const Vec2i& p : result.points) EXPECT_TRUE(ret.emplace(getX(p), getY(p)).second) << getX(p) << ", " << getY(p);
  return ret;
}

/// Expects the indexes, where the overload fills them, to name the points.
void expectIndexesMatch(const Trace& result, Form form, int cols) {
  if (!hasIndexes(form)) {
    EXPECT_TRUE(result.indexes.empty());
    return;
  }
  ASSERT_EQ(result.indexes.size(), result.points.size());
  for (std::size_t i = 0; i != result.points.size(); ++i) {
    const Vec2i& p = result.points[i];
    EXPECT_EQ(static_cast<std::size_t>(result.indexes[i]), static_cast<std::size_t>(getY(p) * cols + getX(p)));
  }
}

/// Expects every overload to trace exactly the expected pixels along one line, as one segment.
void expectTrace(const Segment& line, const Maps& maps, const Pixels& expected, int steps = kSteps) {
  for (const Kind kind : kKinds) {
    for (const Form form : kForms) {
      SCOPED_TRACE(testing::Message() << "kind " << static_cast<int>(kind) << ", form " << static_cast<int>(form)
                                      << ", line " << line);
      const Trace result = trace(kind, form, {line}, copyOf(maps), kMinPix, steps);
      EXPECT_EQ(pixels(result), expected);
      EXPECT_EQ(result.segments.size(), expected.empty() ? std::size_t{0} : std::size_t{1});
      expectIndexesMatch(result, form, maps.edge.cols);
    }
  }
}

Pixels rowPixels(int y, int beg, int end) {
  Pixels ret;
  for (int x = beg; x < end; ++x) ret.emplace(x, y);
  return ret;
}

Pixels colPixels(int x, int beg, int end) {
  Pixels ret;
  for (int y = beg; y < end; ++y) ret.emplace(x, y);
  return ret;
}

}  // namespace

TEST(LineTracerTest, FindsAnEdgeBesideTheLine) {
  constexpr int kRow = 20;
  constexpr int kCol = 25;
  constexpr int kBeg = 5;
  constexpr int kEnd = 35;
  Maps horizontal(kRows, kCols);
  horizontal.row(kRow, kBeg, kEnd);
  Maps vertical(kRows, kCols);
  vertical.col(kCol, kBeg, kEnd);
  const float right = kCols - 1;
  const float bottom = kRows - 1;

  for (const float offset : {-2.0F, -1.4F, -1.0F, -0.6F, 0.0F, 1.0F, 1.4F, 2.0F}) {
    const float y = kRow + offset;
    const float x = kCol + offset;
    expectTrace(segment(0, y, right, y), horizontal, rowPixels(kRow, kBeg, kEnd));
    expectTrace(segment(right, y, 0, y), horizontal, rowPixels(kRow, kBeg, kEnd));
    expectTrace(segment(x, 0, x, bottom), vertical, colPixels(kCol, kBeg, kEnd));
    expectTrace(segment(x, bottom, x, 0), vertical, colPixels(kCol, kBeg, kEnd));
  }

  // Nothing is found without search steps beside the line, or beyond the steps.
  for (const float offset : {-1.0F, 1.0F}) {
    expectTrace(segment(0, kRow + offset, right, kRow + offset), horizontal, {}, 0);
    expectTrace(segment(kCol + offset, 0, kCol + offset, bottom), vertical, {}, 0);
    expectTrace(segment(0, kRow + 3 * offset, right, kRow + 3 * offset), horizontal, {});
    expectTrace(segment(kCol + 3 * offset, 0, kCol + 3 * offset, bottom), vertical, {});
  }

  // The nearer of two edges wins, on either side of the line.
  for (const int side : {-1, 1}) {
    Maps two(kRows, kCols);
    two.row(kRow + side, kBeg, kEnd);
    two.row(kRow - 2 * side, kBeg, kEnd);
    expectTrace(segment(0, kRow, right, kRow), two, rowPixels(kRow + side, kBeg, kEnd));
    Maps two_cols(kRows, kCols);
    two_cols.col(kCol + side, kBeg, kEnd);
    two_cols.col(kCol - 2 * side, kBeg, kEnd);
    expectTrace(segment(kCol, 0, kCol, bottom), two_cols, colPixels(kCol + side, kBeg, kEnd));
  }

  Maps diagonal(kRows, kCols);
  Pixels expected;
  for (int i = kBeg; i < kEnd; ++i) {
    diagonal.set(i, i, kUpRight);
    expected.emplace(i, i);
  }
  for (const float offset : {-1.0F, 1.0F}) {
    expectTrace(segment(2, 2 + offset, 37, 37 + offset), diagonal, expected);
    expectTrace(segment(37, 37 + offset, 2, 2 + offset), diagonal, expected);
  }
}

TEST(LineTracerTest, StaysInsideTheImage) {
  const std::pair<int, int> sizes[] = {{1, 1}, {1, 7}, {7, 1}, {2, 2}, {5, 3}, {20, 30}};
  constexpr int kFrame = 12;
  constexpr int kMark = 2;

  for (const auto& [rows, cols] : sizes) {
    Segments lines;
    const float far = 40;
    for (const float shift : {-11.0F, -3.0F, -1.0F, -0.6F, -0.4F, 0.0F, 0.4F, 0.6F, 1.0F, 3.0F, 11.0F}) {
      for (const float y : {shift, static_cast<float>(rows - 1) + shift}) {
        lines.push_back(segment(-far, y, far, y));
        lines.push_back(segment(far, y, -far, y));
        lines.push_back(segment(0, y, static_cast<float>(cols), y));
      }
      for (const float x : {shift, static_cast<float>(cols - 1) + shift}) {
        lines.push_back(segment(x, -far, x, far));
        lines.push_back(segment(x, far, x, -far));
        lines.push_back(segment(x, 0, x, static_cast<float>(rows)));
      }
      lines.push_back(segment(-far, -far + shift, far, far + shift));
      lines.push_back(segment(-far, far + shift, far, -far + shift));
      lines.push_back(segment(-far, -far / 3 + shift, far, far / 3 + shift));
    }

    for (const Kind kind : kKinds) {
      for (const Form form : kForms) {
        for (const int steps : {0, 2, 10}) {
          SCOPED_TRACE(testing::Message() << rows << " x " << cols << ", kind " << static_cast<int>(kind) << ", form "
                                          << static_cast<int>(form) << ", steps " << steps);
          for (const Segment& line : lines) {
            // The maps are views into larger ones full of edges, so a step outside the image would be noticed.
            Maps outer(rows + 2 * kFrame, cols + 2 * kFrame);
            outer.edge.setTo(kMark);
            outer.dir.setTo(kMark);
            Maps inner = outer;
            const cv::Rect image(kFrame, kFrame, cols, rows);
            inner.edge = outer.edge(image);
            inner.dir = outer.dir(image);
            inner.edge.setTo(255);
            // A direction that fits horizontal lines and both diagonals.
            inner.dir.setTo(line.normalX() * line.normalX() > 0.5F ? kRight : kDown);

            const Trace result = trace(kind, form, {line}, inner, 1, steps);

            for (const Vec2i& p : result.points) {
              ASSERT_TRUE(getX(p) >= 0 && getX(p) < cols && getY(p) >= 0 && getY(p) < rows) << line;
            }
            expectIndexesMatch(result, form, cols);
            for (const EdgeSegment& s : result.segments) ASSERT_LE(s.end(), result.points.size()) << line;
            inner.edge.setTo(kMark);
            inner.dir.setTo(kMark);
            ASSERT_EQ(cv::countNonZero(outer.edge != kMark), 0) << line;
            ASSERT_EQ(cv::countNonZero(outer.dir != kMark), 0) << line;
          }
        }
      }
    }
  }
}

TEST(LineTracerTest, IgnoresASegmentOutsideTheImage) {
  constexpr float kLastCol = kCols - 1;
  constexpr float kLastRow = kRows - 1;
  // Each lies on a line that crosses the image, but ends before it.
  const Segments outside = {segment(-40, -10, -20, 0),
                            segment(-20, 0, -40, -10),
                            segment(kLastCol + 30, kLastRow + 20, kLastCol + 50, kLastRow + 30),
                            segment(-30, -30, -10, -10),
                            segment(kLastCol + 10, -10, kLastCol + 30, -30),
                            segment(-10, kLastRow + 10, -30, kLastRow + 30),
                            segment(10, -40, 15, -20),
                            segment(20, kLastRow + 20, 25, kLastRow + 40),
                            segment(-30, 10, -10, 10),
                            segment(10, kLastRow + 30, 10, kLastRow + 10)};
  Maps maps(kRows, kCols);
  maps.edge.setTo(255);
  for (const Segment& line : outside) {
    // The direction that fits the line, so that nothing but its position keeps it from taking a pixel.
    maps.dir.setTo(mapDir<8>(line.normalX(), line.normalY()));
    for (const Kind kind : kKinds) {
      for (const Form form : {Form::kSegments, Form::kSegment, Form::kSegmentNoIndexes}) {
        for (const int steps : {0, 2, 5}) {
          SCOPED_TRACE(testing::Message() << line << ", kind " << static_cast<int>(kind) << ", form "
                                          << static_cast<int>(form) << ", steps " << steps);
          const Maps traced = copyOf(maps);
          EXPECT_TRUE(trace(kind, form, {line}, traced, 1, steps).points.empty());
          EXPECT_EQ(cv::norm(traced.edge, maps.edge, cv::NORM_INF), 0.0);
          EXPECT_EQ(cv::norm(traced.dir, maps.dir, cv::NORM_INF), 0.0);
        }
      }
    }
  }
}

TEST(LineTracerTest, FindsABorderEdgeFromALineJustOutside) {
  Maps maps(kRows, kCols);
  maps.row(0, 0, kCols);
  for (const float y : {-0.4F, -1.0F, -2.0F, -2.4F})
    expectTrace(segment(0, y, kCols - 1, y), maps, rowPixels(0, 0, kCols));
  expectTrace(segment(0, -3, kCols - 1, -3), maps, {});

  Maps far_side(kRows, kCols);
  far_side.col(kCols - 1, 0, kRows);
  for (const float x : {kCols - 0.6F, kCols + 1.0F, kCols + 1.4F}) {
    expectTrace(segment(x, 0, x, kRows - 1), far_side, colPixels(kCols - 1, 0, kRows));
  }
  expectTrace(segment(kCols + 2, 0, kCols + 2, kRows - 1), far_side, {});
}

TEST(LineTracerTest, FollowsALineAcrossTheWholeImage) {
  constexpr int kWidth = 1200;
  constexpr int kHeight = 900;
  const auto pi = static_cast<float>(CV_PI);

  for (const int row : {0, 1, 450, kHeight - 2, kHeight - 1}) {
    Maps maps(kHeight, kWidth);
    maps.row(row, 0, kWidth);
    const float y = static_cast<float>(row);
    const Pixels expected = rowPixels(row, 0, kWidth);
    expectTrace(segment(0, y, kWidth - 1, y), maps, expected);
    expectTrace(segment(kWidth - 1, y, 0, y), maps, expected);
    // A line given by its normal angle, as a Hough transform finds it, is not exactly horizontal in floating point.
    for (const Line<float, Vec2>& line : {Line<float, Vec2>(pi / 2, y), Line<float, Vec2>(-pi / 2, -y)}) {
      for (const Kind kind : kKinds) {
        SCOPED_TRACE(testing::Message() << "row " << row << ", kind " << static_cast<int>(kind));
        const Trace result = trace(kind, Form::kLines, {Segment(line, 0.0F, 1.0F)}, copyOf(maps));
        EXPECT_EQ(pixels(result), expected);
        EXPECT_EQ(result.segments.size(), std::size_t{1});
      }
    }
  }

  for (const int col : {0, 1, 600, kWidth - 2, kWidth - 1}) {
    Maps maps(kHeight, kWidth);
    maps.col(col, 0, kHeight);
    const float x = static_cast<float>(col);
    const Pixels expected = colPixels(col, 0, kHeight);
    expectTrace(segment(x, 0, x, kHeight - 1), maps, expected);
    expectTrace(segment(x, kHeight - 1, x, 0), maps, expected);
    for (const Line<float, Vec2>& line : {Line<float, Vec2>(0.0F, x), Line<float, Vec2>(pi, -x)}) {
      for (const Kind kind : kKinds) {
        SCOPED_TRACE(testing::Message() << "col " << col << ", kind " << static_cast<int>(kind));
        const Trace result = trace(kind, Form::kLines, {Segment(line, 0.0F, 1.0F)}, copyOf(maps));
        EXPECT_EQ(pixels(result), expected);
        EXPECT_EQ(result.segments.size(), std::size_t{1});
      }
    }
  }

  // A slanted edge has one pixel in every column, so a step that visits a column twice leaves another one out.
  Maps slanted(kHeight, kWidth);
  Pixels expected;
  for (int x = 0; x < kWidth; ++x) {
    const int y = static_cast<int>(std::round(100.0F + 0.3F * static_cast<float>(x)));
    slanted.set(x, y, kDown);
    expected.emplace(x, y);
  }
  expectTrace(segment(0, 100.0F, kWidth - 1, 100.0F + 0.3F * (kWidth - 1)), slanted, expected);
  expectTrace(segment(kWidth - 1, 100.0F + 0.3F * (kWidth - 1), 0, 100.0F), slanted, expected);
}

TEST(LineTracerTest, NumbersSegmentsByLine) {
  // Three lines, the middle one over an edge with a gap. The second and third run against the image axes.
  Maps maps(kRows, kCols);
  maps.row(5, 0, kCols);
  maps.row(20, 0, 20);
  maps.row(20, 30, kCols);
  maps.col(45, 25, kRows);
  const Segments lines = {segment(0, 5, kCols - 1, 5), segment(kCols - 1, 20, 0, 20), segment(45, kRows - 1, 45, 25)};
  const int ids[] = {0, 1, 1, 2};
  const std::size_t sizes[] = {kCols, kCols - 30, 20, kRows - 25};

  for (const Kind kind : kKinds) {
    for (const Form form : kForms) {
      SCOPED_TRACE(testing::Message() << "kind " << static_cast<int>(kind) << ", form " << static_cast<int>(form));
      const Trace result = trace(kind, form, lines, copyOf(maps));

      ASSERT_EQ(result.segments.size(), std::size_t{4});
      std::size_t beg = 0;
      for (std::size_t i = 0; i != result.segments.size(); ++i) {
        const EdgeSegment& s = result.segments[i];
        EXPECT_EQ(s.id(), ids[i]);
        EXPECT_EQ(s.flags(), ES_NONE);
        EXPECT_EQ(s.begin(), beg);
        ASSERT_EQ(s.size(), sizes[i]);
        beg = s.end();
        const Vec2i& first = result.points[s.first()];
        const Vec2i& last = result.points[s.last()];
        const Segment& line = lines[static_cast<std::size_t>(ids[i])];
        EXPECT_GT(line.directionX() * static_cast<float>(getX(last) - getX(first)) +
                      line.directionY() * static_cast<float>(getY(last) - getY(first)),
                  0.0F)
            << "segment " << i << " runs against its line";
      }
    }
  }
}

namespace {

/// Traces a line through the middle of the image over edge pixels of one direction.
template <int DM>
void expectBothContrasts() {
  constexpr int kSize = 30;
  constexpr int kMid = kSize / 2;
  // The step along a line whose gradient has the direction 0 to 3, modulo 180 degrees.
  const std::pair<int, int> along[] = {{1, 0}, {1, 1}, {0, 1}, {1, -1}};

  for (int direction = 0; direction < 8; ++direction) {
    const auto [dx, dy] = along[direction % 4];
    Maps maps(kSize, kSize);
    Pixels expected;
    for (int i = -10; i <= 10; ++i) {
      maps.set(kMid + i * dx, kMid + i * dy, static_cast<signed char>(direction));
      expected.emplace(kMid + i * dx, kMid + i * dy);
    }
    const auto x1 = static_cast<float>(kMid - 12 * dx);
    const auto y1 = static_cast<float>(kMid - 12 * dy);
    const auto x2 = static_cast<float>(kMid + 12 * dx);
    const auto y2 = static_cast<float>(kMid + 12 * dy);

    // Swapping the ends of a line turns its normal around.
    for (const Segment& line : {segment(x1, y1, x2, y2), segment(x2, y2, x1, y1)}) {
      for (const Kind kind : {Kind::kDirmap, Kind::kEdgeAndDirmap}) {
        for (const Form form : kForms) {
          SCOPED_TRACE(testing::Message()
                       << "DM " << DM << ", direction " << direction << ", kind " << static_cast<int>(kind) << ", form "
                       << static_cast<int>(form) << ", line " << line);
          EXPECT_EQ(pixels(trace<DM>(kind, form, {line}, copyOf(maps))), expected);
        }
      }
    }
  }
}

/// Puts a pixel of the given direction on the line, with a fitting edge beside it, and expects the column to stay
/// empty.
template <int DM>
void expectStop(Kind kind, signed char direction) {
  Maps maps(kRows, kCols);
  maps.row(20, 0, kCols);
  maps.row(21, 0, kCols);
  Pixels expected = rowPixels(20, 0, kCols);
  maps.set(10, 20, direction);
  expected.erase({10, 20});
  for (const Form form : kForms) {
    SCOPED_TRACE(testing::Message() << "DM " << DM << ", kind " << static_cast<int>(kind) << ", direction "
                                    << static_cast<int>(direction) << ", form " << static_cast<int>(form));
    EXPECT_EQ(pixels(trace<DM>(kind, form, {segment(0, 20, kCols - 1, 20)}, copyOf(maps))), expected);
  }
}

}  // namespace

TEST(LineTracerTest, FollowsBothContrasts) {
  expectBothContrasts<4>();
  expectBothContrasts<8>();

  // An edge across the line stops the search, and so does an edge pixel the direction map does not mark.
  for (const signed char direction : {kRight, static_cast<signed char>(6)}) {
    expectStop<4>(Kind::kDirmap, direction);
    expectStop<8>(Kind::kDirmap, direction);
    expectStop<4>(Kind::kEdgeAndDirmap, direction);
    expectStop<8>(Kind::kEdgeAndDirmap, direction);
  }
  expectStop<4>(Kind::kEdgeAndDirmap, kNoEdge);
  expectStop<8>(Kind::kEdgeAndDirmap, kNoEdge);
}

TEST(LineTracerTest, SplitsPointsAtGaps) {
  // a row of 20 points, one of 10 after a gap of the allowed size, one of 9 and one of 10 after gaps of one more
  std::vector<Vec2i> points;
  const auto add = [&](int x, int y, int count) {
    for (int i = 0; i != count; ++i) points.emplace_back(x + i, y);
  };
  add(0, 0, 20);
  add(19 + kMaxGap, 0, 10);
  add(28 + 2 * kMaxGap + 1, 0, 9);
  add(28 + 2 * kMaxGap + 9, kMaxGap + 1, 10);

  LineTracer<float, Vec2, Vec2i> tracer(kMinPix, kMaxGap, kSteps);
  constexpr int kId = 7;
  const auto expect_segments = [&](const EdgeSegmentVector& segments,
                                   const std::vector<std::pair<std::size_t, std::size_t>>& expected) {
    ASSERT_EQ(segments.size(), expected.size());
    for (std::size_t i = 0; i != expected.size(); ++i) {
      SCOPED_TRACE(i);
      EXPECT_EQ(segments[i].begin(), expected[i].first);
      EXPECT_EQ(segments[i].end(), expected[i].second);
      EXPECT_EQ(segments[i].id(), kId);
      EXPECT_EQ(segments[i].flags(), ES_NONE);
    }
  };

  EdgeSegmentVector segments;
  tracer.tracePointList(points, segments, kId);
  expect_segments(segments, {{0, 30}, {39, 49}});

  // the segments of a part refer to all points
  segments.clear();
  tracer.tracePoints(EdgeSegment(5, 45), points, segments, kId);
  expect_segments(segments, {{5, 30}});
  tracer.tracePoints(EdgeSegment(39, 49), points, segments, kId);
  expect_segments(segments, {{5, 30}, {39, 49}});

  segments.clear();
  tracer.tracePoints(points.data() + 39, points.data() + 49, segments, 100, kId);
  expect_segments(segments, {{100, 110}});

  // nothing without points, and nothing for a part that reaches beyond them
  segments.clear();
  tracer.tracePointList({}, segments, kId);
  tracer.tracePoints(EdgeSegment(0, 0), {}, segments, kId);
  tracer.tracePoints(EdgeSegment(0, 50), points, segments, kId);
  EXPECT_TRUE(segments.empty());
}
