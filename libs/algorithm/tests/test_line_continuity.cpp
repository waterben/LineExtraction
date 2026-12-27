//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************

#include <algorithm/line_continuity.hpp>

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <random>
#include <utility>
#include <vector>

using namespace lsfm;

namespace {

// =============================================================================
// Reference: the optimizer's definition, comparing every pair of lines.
// Written out here on purpose, so that it does not change when the optimizer's
// search does.
// =============================================================================

template <class FT>
struct Parameters {
  FT max_dist = 20;
  FT angle_error = 5;
  FT distance_error = 3;
  FT parallel_error = 10;
  ContinuityMergeType merge_type = ContinuityMergeType::STANDARD;
  FT accuracy = 2;
  FT threshold = 10;
};

template <class FT>
class PairwiseReference {
  using Segment = LineSegment<FT>;
  using Point = typename Segment::point_type;

 public:
  explicit PairwiseReference(const Parameters<FT>& p) : p_(p) {}

  std::vector<Segment> optimize(const std::vector<Segment>& input, const cv::Mat& magnitude = cv::Mat()) const {
    std::vector<Segment> working(input);
    std::vector<bool> used(working.size(), false);
    bool merged_any = !working.empty();
    while (merged_any) {
      merged_any = false;
      for (std::size_t i = 0; i < working.size(); ++i) {
        if (used[i]) continue;
        for (std::size_t j = i + 1; j < working.size(); ++j) {
          if (used[j] || !can_merge(working[i], working[j], magnitude)) continue;
          working[i] = merge(working[i], working[j]);
          used[j] = true;
          merged_any = true;
        }
      }
      if (merged_any) {
        std::vector<Segment> next;
        for (std::size_t i = 0; i < working.size(); ++i) {
          if (!used[i]) next.push_back(working[i]);
        }
        working = std::move(next);
        used.assign(working.size(), false);
      }
    }
    return working;
  }

 private:
  static FT distance(const Point& p, const Point& q) {
    const FT dx = getX(p) - getX(q);
    const FT dy = getY(p) - getY(q);
    return std::sqrt(dx * dx + dy * dy);
  }

  bool can_merge(const Segment& a, const Segment& b, const cv::Mat& magnitude) const {
    const Point as = a.startPoint(), ae = a.endPoint(), bs = b.startPoint(), be = b.endPoint();
    FT angle = std::abs(std::atan2(getY(ae) - getY(as), getX(ae) - getX(as)) -
                        std::atan2(getY(be) - getY(bs), getX(be) - getX(bs)));
    if (angle > static_cast<FT>(CV_PI)) angle = static_cast<FT>(2 * CV_PI) - angle;
    if (angle > static_cast<FT>(CV_PI / 2)) angle = static_cast<FT>(CV_PI) - angle;
    if (angle * static_cast<FT>(180.0 / CV_PI) > p_.angle_error) return false;

    if (std::min({distance(as, bs), distance(as, be), distance(ae, bs), distance(ae, be)}) > p_.max_dist) return false;

    const FT dx = getX(ae) - getX(as);
    const FT dy = getY(ae) - getY(as);
    const FT len = std::sqrt(dx * dx + dy * dy);
    FT off = 0;
    FT gap = 0;
    if (!(len < static_cast<FT>(1e-10))) {
      const FT mx = (getX(bs) + getX(be)) / 2;
      const FT my = (getY(bs) + getY(be)) / 2;
      off = std::abs(dy * (mx - getX(as)) - dx * (my - getY(as))) / len;
      const FT nx = dx / len, ny = dy / len;
      const auto project = [&](const Point& p) { return (getX(p) - getX(as)) * nx + (getY(p) - getY(as)) * ny; };
      const FT a1 = project(as), a2 = project(ae), b1 = project(bs), b2 = project(be);
      gap = std::max(std::max(std::min(a1, a2) - std::max(b1, b2), std::min(b1, b2) - std::max(a1, a2)),
                     static_cast<FT>(0));
    }
    if (off > p_.distance_error) return false;
    if (gap <= p_.parallel_error) return true;
    if (magnitude.empty()) return false;

    const std::array<std::pair<Point, Point>, 4> paths = {{{ae, bs}, {ae, be}, {as, bs}, {as, be}}};
    FT best = 0;
    for (const auto& path : paths) {
      const FT dist = distance(path.first, path.second);
      if (dist > p_.max_dist || dist < static_cast<FT>(1e-6)) continue;
      best = std::max(best, mean_along(path.first, path.second, magnitude, dist));
    }
    return best >= p_.threshold;
  }

  /// Mean magnitude of the samples inside the image; the magnitude is CV_64F.
  FT mean_along(const Point& from, const Point& to, const cv::Mat& magnitude, FT dist) const {
    const int n = std::max(2, static_cast<int>(dist / std::max(p_.accuracy, static_cast<FT>(0.5))));
    FT sum = 0;
    int valid = 0;
    for (int s = 0; s <= n; ++s) {
      const FT t = static_cast<FT>(s) / static_cast<FT>(n);
      const int x = static_cast<int>(std::round(static_cast<double>(getX(from) + t * (getX(to) - getX(from)))));
      const int y = static_cast<int>(std::round(static_cast<double>(getY(from) + t * (getY(to) - getY(from)))));
      if (x >= 0 && x < magnitude.cols && y >= 0 && y < magnitude.rows) {
        sum += static_cast<FT>(magnitude.at<double>(y, x));
        ++valid;
      }
    }
    return valid > 0 ? sum / static_cast<FT>(valid) : static_cast<FT>(0);
  }

  Segment merge(const Segment& a, const Segment& b) const {
    Point as = a.startPoint(), ae = a.endPoint(), bs = b.startPoint(), be = b.endPoint();
    Point s, e;
    if (p_.merge_type == ContinuityMergeType::AVG) {
      const FT along = (getX(ae) - getX(as)) * (getX(be) - getX(bs)) + (getY(ae) - getY(as)) * (getY(be) - getY(bs));
      if (along < 0) std::swap(bs, be);
      s = Point((getX(as) + getX(bs)) / 2, (getY(as) + getY(bs)) / 2);
      e = Point((getX(ae) + getX(be)) / 2, (getY(ae) + getY(be)) / 2);
    } else {
      const std::array<Point, 4> pts = {{as, ae, bs, be}};
      FT longest = 0;
      std::size_t first = 0, second = 1;
      for (std::size_t i = 0; i < pts.size(); ++i) {
        for (std::size_t j = i + 1; j < pts.size(); ++j) {
          const FT dx = getX(pts[i]) - getX(pts[j]);
          const FT dy = getY(pts[i]) - getY(pts[j]);
          if (dx * dx + dy * dy > longest) {
            longest = dx * dx + dy * dy;
            first = i;
            second = j;
          }
        }
      }
      s = pts[first];
      e = pts[second];
    }
    // The side of the first line's normal is kept.
    const Segment line(s, e);
    return line.normalX() * a.normalX() + line.normalY() * a.normalY() < 0 ? Segment(e, s) : line;
  }

  Parameters<FT> p_;
};

// =============================================================================
// Input
// =============================================================================

/// Pieces of a few shared lines, so that many pairs join, among single lines. The end points of a piece run either way.
template <class FT>
std::vector<LineSegment<FT>> random_segments(unsigned seed, int count, double size) {
  std::mt19937 gen(seed);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  const auto uniform = [&](double low, double high) { return low + (high - low) * unit(gen); };

  struct Base {
    double x, y, angle;
  };
  std::vector<Base> bases;
  bases.reserve(static_cast<std::size_t>(count) / 10 + 1);
  for (int i = 0; i < count / 10 + 1; ++i) {
    bases.push_back({uniform(0, size), uniform(0, size), uniform(0, CV_PI)});
  }

  std::vector<LineSegment<FT>> segments;
  segments.reserve(static_cast<std::size_t>(count));
  for (int i = 0; i < count; ++i) {
    double x = uniform(0, size), y = uniform(0, size), angle = uniform(0, 2 * CV_PI);
    if (unit(gen) < 0.7) {
      const Base& base = bases[gen() % bases.size()];
      const double t = uniform(-size / 2, size / 2);
      angle = base.angle + uniform(-0.04, 0.04);
      x = base.x + t * std::cos(base.angle) + uniform(-1.5, 1.5);
      y = base.y + t * std::sin(base.angle) + uniform(-1.5, 1.5);
    }
    // Some lines of no length, which have no direction and no normal.
    const double length = unit(gen) < 0.02 ? 0.0 : uniform(2, 30);
    cv::Point_<FT> from(static_cast<FT>(x), static_cast<FT>(y));
    cv::Point_<FT> to(static_cast<FT>(x + length * std::cos(angle)), static_cast<FT>(y + length * std::sin(angle)));
    if (unit(gen) < 0.5) std::swap(from, to);
    segments.emplace_back(from, to);
  }
  return segments;
}

cv::Mat random_magnitude(unsigned seed, int size) {
  cv::Mat magnitude(size, size, CV_64F);
  cv::RNG rng(seed);
  rng.fill(magnitude, cv::RNG::UNIFORM, 0.0, 20.0);
  return magnitude;
}

/// Exactly the same lines in the same order.
template <class FT>
void expect_identical(const std::vector<LineSegment<FT>>& actual, const std::vector<LineSegment<FT>>& expected) {
  ASSERT_EQ(actual.size(), expected.size());
  for (std::size_t i = 0; i < actual.size(); ++i) {
    SCOPED_TRACE(i);
    const auto a = actual[i].endPoints(), e = expected[i].endPoints();
    for (int k = 0; k < 4; ++k) {
      if (std::isnan(e[k])) {
        EXPECT_TRUE(std::isnan(a[k]));
      } else {
        EXPECT_EQ(a[k], e[k]);
      }
    }
    if (!std::isnan(expected[i].normalX())) {
      EXPECT_EQ(actual[i].normalX(), expected[i].normalX());
      EXPECT_EQ(actual[i].normalY(), expected[i].normalY());
    }
  }
}

/// Compare the optimizer with the reference; return how many lines were joined away.
template <class FT>
std::size_t compare(const std::vector<LineSegment<FT>>& input,
                    const Parameters<FT>& p,
                    const cv::Mat& magnitude = cv::Mat()) {
  const LineContinuityOptimizer<FT> optimizer(p.max_dist, p.angle_error, p.distance_error, p.parallel_error,
                                              p.merge_type, p.accuracy, p.threshold);
  std::vector<LineSegment<FT>> actual;
  if (magnitude.empty()) {
    optimizer.optimize(input, actual);
  } else {
    optimizer.optimize(input, actual, magnitude);
  }
  const auto expected = PairwiseReference<FT>(p).optimize(input, magnitude);
  expect_identical(actual, expected);
  return input.size() - expected.size();
}

}  // namespace

// =============================================================================
// The optimizer joins what a comparison of every pair joins
// =============================================================================

TEST(LineContinuityOptimizerTest, EqualsThePairwiseComparisonOnRandomLines) {
  std::size_t joined = 0;
  for (unsigned seed = 0; seed < 24; ++seed) {
    for (const auto type : {ContinuityMergeType::STANDARD, ContinuityMergeType::AVG}) {
      SCOPED_TRACE(testing::Message() << "seed " << seed << " type " << static_cast<int>(type));
      Parameters<double> p;
      p.merge_type = type;
      p.max_dist = std::array<double, 4>{5, 20, 60, 2.5}[seed % 4];
      const double size = seed % 3 == 0 ? 150 : 600;
      const auto input = random_segments<double>(seed, 250, size);

      joined += compare(input, p);

      p.parallel_error = 2;
      joined += compare(input, p, random_magnitude(seed, static_cast<int>(size)));
    }
  }
  // The sets are only a test if lines in them join.
  EXPECT_GT(joined, 1000u);
}

TEST(LineContinuityOptimizerTest, EqualsThePairwiseComparisonOnTenThousandLines) {
  const auto input = random_segments<double>(11, 10000, 4000);
  EXPECT_GT(compare(input, Parameters<double>{}), 100u);
}

TEST(LineContinuityOptimizerTest, EqualsThePairwiseComparisonForFloatLines) {
  for (unsigned seed = 100; seed < 108; ++seed) {
    for (const auto type : {ContinuityMergeType::STANDARD, ContinuityMergeType::AVG}) {
      SCOPED_TRACE(testing::Message() << "seed " << seed << " type " << static_cast<int>(type));
      Parameters<float> p;
      p.merge_type = type;
      const auto input = random_segments<float>(seed, 250, 300);
      compare(input, p);
      compare(input, p, random_magnitude(seed, 300));
    }
  }
}

TEST(LineContinuityOptimizerTest, EqualsThePairwiseComparisonForAnyMaxDist) {
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  auto input = random_segments<double>(7, 150, 200);
  // Lines that meet in a point, so that they join at a distance of 0.
  input.emplace_back(cv::Point2d(0, 500), cv::Point2d(10, 500));
  input.emplace_back(cv::Point2d(10, 500), cv::Point2d(20, 500));
  for (const double max_dist : {0.0, 1e-300, 1e-9, 0.25, 1e6, 1e12, 1e308, inf, -1.0, nan}) {
    SCOPED_TRACE(max_dist);
    Parameters<double> p;
    p.max_dist = max_dist;
    compare(input, p);
  }
}

TEST(LineContinuityOptimizerTest, EqualsThePairwiseComparisonFarFromTheOrigin) {
  for (const double offset : {1e7, -3e9, 1e17, 1e300}) {
    SCOPED_TRACE(offset);
    auto input = random_segments<double>(3, 150, 200);
    for (std::size_t i = 0; i < input.size(); i += 2) {
      const auto ends = input[i].endPoints();
      input[i] = LineSegment<double>(cv::Point2d(ends[0] + offset, ends[1]), cv::Point2d(ends[2] + offset, ends[3]));
    }
    compare(input, Parameters<double>{});
  }
}

TEST(LineContinuityOptimizerTest, EqualsThePairwiseComparisonWithLinesThatAreNotFinite) {
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  auto input = random_segments<double>(5, 120, 200);
  input.insert(input.begin() + 3, LineSegment<double>(cv::Point2d(nan, 1), cv::Point2d(5, 1)));
  input.insert(input.begin() + 40, LineSegment<double>(cv::Point2d(1, 1), cv::Point2d(inf, 1)));
  compare(input, Parameters<double>{});
}

TEST(LineContinuityOptimizerTest, EqualsThePairwiseComparisonWhereAnEndReachesFourColumns) {
  // With the default max_dist, rounding puts the reach around the first end into four columns of cells.
  std::vector<LineSegment2d> input = {LineSegment2d(cv::Point2d(40.04199999999999, 0), cv::Point2d(300, 0)),
                                      LineSegment2d(cv::Point2d(302, 0), cv::Point2d(330, 0))};
  // Lines far off that join nothing, so that the grid is shorter than going through all lines.
  for (int i = 0; i < 20; ++i) {
    input.emplace_back(cv::Point2d(1000.0 * i, 5000), cv::Point2d(1000.0 * i + 10, 5000));
  }

  EXPECT_EQ(compare(input, Parameters<double>{}), 1u);
}

TEST(LineContinuityOptimizerTest, EqualsThePairwiseComparisonAtTheCellBorders) {
  std::size_t joined = 0;
  for (unsigned seed = 0; seed < 40; ++seed) {
    SCOPED_TRACE(seed);
    std::mt19937 gen(seed);
    Parameters<double> p;
    p.max_dist = std::array<double, 4>{20, 2.5, 7, 63}[seed % 4];
    // The side of a cell of the grid for this max_dist.
    const double cell = p.max_dist * 1.001 + 0.001;
    // A multiple of the cell size, or the number next to it.
    const auto border = [&](int k) {
      const double x = k * cell;
      const auto side = gen() % 3;
      return side == 2 ? x : std::nextafter(x, side == 0 ? -1e9 : 1e9);
    };
    std::vector<LineSegment2d> input;
    for (int i = 0; i < 150; ++i) {
      const int column = static_cast<int>(gen() % 120) - 20;
      const double y = 200.0 * static_cast<double>(gen() % 4);
      input.emplace_back(cv::Point2d(border(column), y),
                         cv::Point2d(border(column + 1 + static_cast<int>(gen() % 3)), y));
    }
    joined += compare(input, p);
  }
  EXPECT_GT(joined, 1000u);
}

// =============================================================================
// The side of a joined line
// =============================================================================

TEST(LineContinuityOptimizerTest, JoinedLineKeepsTheSideOfTheFirstLine) {
  for (const auto type : {ContinuityMergeType::STANDARD, ContinuityMergeType::AVG}) {
    for (const bool reversed : {false, true}) {
      SCOPED_TRACE(testing::Message() << "type " << static_cast<int>(type) << " reversed " << reversed);
      // Two pieces of one line with a gap of 2, both running the same way.
      LineSegment2d first(cv::Point2d(10, 0), cv::Point2d(0, 0));
      LineSegment2d second(cv::Point2d(22, 0), cv::Point2d(12, 0));
      if (reversed) {
        first = LineSegment2d(cv::Point2d(0, 0), cv::Point2d(10, 0));
        second = LineSegment2d(cv::Point2d(12, 0), cv::Point2d(22, 0));
      }
      const LineContinuityOptimizer<double> optimizer(20, 5, 3, 10, type);

      std::vector<LineSegment2d> output;
      optimizer.optimize({first, second}, output);

      ASSERT_EQ(output.size(), 1u);
      EXPECT_DOUBLE_EQ(output[0].normalX(), first.normalX());
      EXPECT_DOUBLE_EQ(output[0].normalY(), first.normalY());
    }
  }
}
