/// @file line_matching_eval.cpp
/// @brief How many line matches between two views are right, for the pairwise, the stereo and the motion
///        matcher and for the global rotation filter.
///
/// Two kinds of pairs give the ground truth. A photo and a copy of it, shifted, turned, scaled or tilted by a
/// known homography, and the rectified stereo pairs of Middlebury with their disparity maps. Both images go
/// through `LsdCC`, and the lines are described by LBD for the pairwise matcher. The other matchers bring their
/// own descriptor. A match is right if the line of the first image, carried into the second one by the ground
/// truth, lies on the line it was matched to and runs the same way.
///
/// The program uses the public classes alone, so it builds against earlier versions of the library too, which
/// gives the values before a change on the same data.
///
///     line_matching_eval --middlebury <MiddEval3-Q> --disparity <trainingQ> [--photos <folder>]
///
/// The photos are the validation set of BSDS500, which Bazel fetches, unless `--photos` names another folder.
/// `--limit <n>` takes the first n photos (100 by default).
///
///     line_matching_eval --motion-crops <folder>
///
/// measures the motion matcher alone on larger movements: two views are cut out of each photo of the folder,
/// apart by a known movement, each with noise of its own. A photo on which the matcher throws counts as
/// stopped.

#include "bsds500.hpp"
#include <lfd/FeatureDescriptorLBD.hpp>
#include <lfd/FeatureMatcher.hpp>
#include <lfd/GlobalRotationFilter.hpp>
#include <lfd/MotionLineMatcher.hpp>
#include <lfd/PairwiseLineMatcher.hpp>
#include <lfd/StereoLineMatcher.hpp>
#include <lsd/lsd_cc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <map>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

namespace fs = std::filesystem;
using namespace lsfm;

namespace {

using FT = float;
using Segments = std::vector<LineSegment<FT>>;
using Matches = std::vector<DescriptorMatch<FT>>;
using Lbd = FdcLBD<FT, LineSegment<FT>, FT, RoundNearestInterpolator<FT, FT>>;
using LbdDesc = FdLBD<FT>;

constexpr FT kMinLength = 15;       ///< Shortest segment that is matched, in pixels
constexpr double kMaxDistance = 3;  ///< Largest distance of a right match, in pixels
constexpr double kMaxAngle = 5;     ///< Largest difference in direction of a right match, in degrees
constexpr int kCandidates = 5;      ///< Candidates per line of the pairwise matcher

/// @brief The lines of an image and what the descriptors are computed from.
struct View {
  cv::Mat img, gx, gy;
  Segments lines;
};

View detect(const cv::Mat& img) {
  View v;
  v.img = img;
  LsdCC<FT> detector;
  detector.detect(img);
  for (const auto& l : detector.lineSegments())
    if (l.length() >= kMinLength) v.lines.push_back(l);
  cv::Sobel(img, v.gx, CV_16S, 1, 0);
  cv::Sobel(img, v.gy, CV_16S, 0, 1);
  return v;
}

/// @brief Where a point of the first image lies in the second one, or nothing where that is unknown.
using Transfer = bool (*)(const void* truth, double x, double y, double& u, double& w);

bool byHomography(const void* truth, double x, double y, double& u, double& w) {
  const cv::Matx33d& h = *static_cast<const cv::Matx33d*>(truth);
  const cv::Vec3d p = h * cv::Vec3d(x, y, 1);
  u = p[0] / p[2];
  w = p[1] / p[2];
  return true;
}

bool byDisparity(const void* truth, double x, double y, double& u, double& w) {
  const cv::Mat& d = *static_cast<const cv::Mat*>(truth);
  const int c = static_cast<int>(std::lround(x)), r = static_cast<int>(std::lround(y));
  if (c < 0 || r < 0 || c >= d.cols || r >= d.rows) return false;
  const float value = d.at<float>(r, c);
  if (!std::isfinite(value)) return false;
  u = x - static_cast<double>(value);
  w = y;
  return true;
}

/// @brief Which pairs of lines are right, one row per line of the first view.
std::vector<std::vector<char>> groundTruth(const View& a, const View& b, Transfer transfer, const void* truth) {
  constexpr int samples = 11;
  std::vector<std::vector<char>> right(a.lines.size(), std::vector<char>(b.lines.size(), 0));
  std::vector<cv::Point2d> moved;
  for (std::size_t i = 0; i != a.lines.size(); ++i) {
    const auto s = a.lines[i].startPoint();
    const auto e = a.lines[i].endPoint();
    moved.clear();
    for (int k = 0; k != samples; ++k) {
      const double t = static_cast<double>(k) / (samples - 1);
      cv::Point2d p;
      if (transfer(truth, static_cast<double>(s.x()) + t * static_cast<double>(e.x() - s.x()),
                   static_cast<double>(s.y()) + t * static_cast<double>(e.y() - s.y()), p.x, p.y))
        moved.push_back(p);
    }
    if (moved.size() < samples / 2) continue;
    const cv::Point2d dir = moved.back() - moved.front();
    for (std::size_t j = 0; j != b.lines.size(); ++j) {
      const auto bs = b.lines[j].startPoint();
      const auto be = b.lines[j].endPoint();
      const cv::Point2d o(static_cast<double>(bs.x()), static_cast<double>(bs.y()));
      cv::Point2d axis(static_cast<double>(be.x()) - o.x, static_cast<double>(be.y()) - o.y);
      const double length = std::hypot(axis.x, axis.y);
      axis *= 1 / length;
      const double turn = std::abs(std::atan2(axis.x * dir.y - axis.y * dir.x, axis.dot(dir)));
      // the direction counts: the other edge of a thin bar runs the opposite way and is another line
      if (turn > kMaxAngle * std::numbers::pi / 180) continue;
      double lo = 1e30, hi = -1e30, off = 0;
      for (const auto& p : moved) {
        const cv::Point2d q = p - o;
        const double along = q.dot(axis);
        lo = std::min(lo, along);
        hi = std::max(hi, along);
        off += std::abs(axis.x * q.y - axis.y * q.x);
      }
      if (off / static_cast<double>(moved.size()) > kMaxDistance) continue;
      const double overlap = std::min(hi, length) - std::max(lo, 0.0);
      right[i][j] = overlap > 0.3 * std::min(hi - lo, length) ? 1 : 0;
    }
  }
  return right;
}

/// @brief Sums over the pairs of one case.
struct Score {
  long matches = 0, right = 0, possible = 0, lines = 0, pairs = 0;
  double ms = 0;
};

/// @brief The share of pairs the rotation filter keeps, and the pairs on which it went wrong.
struct FilterScore {
  long right = 0, rightKept = 0, wrong = 0, wrongRejected = 0, wrongRotation = 0, pairs = 0;
};

std::map<std::string, std::map<std::string, Score>> scores;
std::map<std::string, FilterScore> filterScores;

void count(const std::string& matcher,
           const std::string& name,
           const std::vector<std::vector<char>>& right,
           const Matches& matches,
           double ms) {
  Score& s = scores[matcher][name];
  s.pairs += 1;
  s.ms += ms;
  s.lines += static_cast<long>(right.size());
  for (const auto& row : right) s.possible += std::any_of(row.begin(), row.end(), [](char c) { return c != 0; });
  for (const auto& m : matches) {
    s.matches += 1;
    s.right += right[static_cast<std::size_t>(m.queryIdx)][static_cast<std::size_t>(m.matchIdx)];
  }
}

template <class F>
double timed(F&& f) {
  const auto start = std::chrono::steady_clock::now();
  f();
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

void pairwise(const std::string& name, const View& a, const View& b, const std::vector<std::vector<char>>& right) {
  if (a.lines.empty() || b.lines.empty()) return;
  cv::Mat ax, ay, bx, by;
  a.gx.convertTo(ax, CV_32F);
  a.gy.convertTo(ay, CV_32F);
  b.gx.convertTo(bx, CV_32F);
  b.gy.convertTo(by, CV_32F);
  Lbd left(ax, ay), other(bx, by);
  std::vector<LbdDesc> da, db;
  left.createList(a.lines, da);
  other.createList(b.lines, db);

  FmBruteForce<FT, LbdDesc> brute;
  brute.train(da, db);
  Matches nearest;
  brute.knn(nearest, kCandidates);
  std::vector<Matches> candidates(a.lines.size());
  for (const auto& m : nearest)
    if (std::isfinite(m.distance)) candidates[static_cast<std::size_t>(m.queryIdx)].push_back(m);

  PairwiseLineMatcher<FT, LbdDesc> matcher;
  Matches result;
  const double ms = timed([&] { matcher.match2D(a.lines, b.lines, da, db, candidates, result); });
  count("pairwise", name, right, result, ms);
}

void motion(const std::string& name,
            const View& a,
            const View& b,
            const std::vector<std::vector<char>>& right,
            std::pair<FT, FT> movement,
            FT distTh) {
  using Matcher = MotionLineMatcher<FT>;
  const auto images = [](const View& v) {
    MatMap m;
    m["img"] = v.img;
    m["gx"] = v.gx;
    m["gy"] = v.gy;
    return m;
  };
  // the first view is the new frame, the second one the previous frame
  typename Matcher::descriptor_creator now(images(a)), before(images(b));
  Matcher matcher(now, before, a.img.cols, a.img.rows);
  if (distTh >= 0) matcher.setOption("distTh", static_cast<double>(distTh));
  Matches result;
  const double ms = timed([&] { matcher.match(a.lines, b.lines, movement, result); });
  count(distTh >= 0 ? "motion, distTh 40" : "motion", name, right, result, ms);
}

void stereo(const std::string& name, const View& a, const View& b, const std::vector<std::vector<char>>& right) {
  using Matcher = StereoLineMatcher<FT>;
  const auto images = [](const View& v) {
    MatMap m;
    m["img"] = v.img;
    m["gx"] = v.gx;
    m["gy"] = v.gy;
    return m;
  };
  typename Matcher::descriptor_creator left(images(a)), other(images(b));
  for (const double distTh : {-1.0, 5000.0}) {
    Matcher matcher(left, other, a.img.rows);
    if (distTh >= 0) matcher.setOption("distTh", distTh);
    Matches result;
    const double ms = timed([&] { matcher.match(a.lines, b.lines, result); });
    count(distTh < 0 ? "stereo" : "stereo, distTh 5000", name, right, result, ms);
  }
}

void rotationFilter(const std::string& name,
                    const View& a,
                    const View& b,
                    const std::vector<std::vector<char>>& right) {
  if (a.lines.empty() || b.lines.empty()) return;
  GlobalRotationFilter<FT, Segments> filter;
  filter.train(a.lines, b.lines);
  FilterScore& s = filterScores[name];
  long rightHere = 0, keptHere = 0;
  for (std::size_t i = 0; i != a.lines.size(); ++i) {
    for (std::size_t j = 0; j != b.lines.size(); ++j) {
      const bool rejected = filter.filter(static_cast<int>(i), static_cast<int>(j));
      if (right[i][j] != 0) {
        ++rightHere;
        keptHere += rejected ? 0 : 1;
      } else {
        ++s.wrong;
        s.wrongRejected += rejected ? 1 : 0;
      }
    }
  }
  s.pairs += 1;
  s.right += rightHere;
  s.rightKept += keptHere;
  // most of the right pairs rejected: the filter took a wrong rotation
  if (rightHere > 0 && 2 * keptHere < rightHere) ++s.wrongRotation;
}

/// @brief A view of the photo through a homography.
struct Change {
  std::string name;
  double angle, scale, dx, dy, tilt;
};

cv::Matx33d homography(const Change& c, const cv::Size& size) {
  const cv::Mat turn = cv::getRotationMatrix2D(
      cv::Point2f(static_cast<float>(size.width) / 2, static_cast<float>(size.height) / 2), c.angle, c.scale);
  cv::Matx33d h = cv::Matx33d::eye();
  for (int r = 0; r != 2; ++r)
    for (int col = 0; col != 3; ++col) h(r, col) = turn.at<double>(r, col);
  h(0, 2) += c.dx;
  h(1, 2) += c.dy;
  if (c.tilt > 0) {
    const float w = static_cast<float>(size.width), ht = static_cast<float>(size.height);
    const float t = static_cast<float>(c.tilt);
    const std::array<cv::Point2f, 4> from{{{0, 0}, {w, 0}, {w, ht}, {0, ht}}};
    const std::array<cv::Point2f, 4> to{{{t * w, t * ht}, {w, 0}, {w, ht}, {t * w, (1 - t) * ht}}};
    const cv::Mat p = cv::getPerspectiveTransform(from.data(), to.data());
    h = cv::Matx33d(p.ptr<double>()) * h;
  }
  return h;
}

/// @brief Read a PFM file of one channel; rows are stored from the bottom up.
cv::Mat readPfm(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  std::string magic;
  int width = 0, height = 0;
  float scale = 0;
  in >> magic >> width >> height >> scale;
  in.get();
  if (!in || magic != "Pf" || scale >= 0) return cv::Mat();  // little endian only
  cv::Mat d(height, width, CV_32F);
  for (int r = height - 1; r >= 0; --r)
    in.read(reinterpret_cast<char*>(d.ptr<float>(r)), static_cast<std::streamsize>(width) * 4);
  return in ? d : cv::Mat();
}

std::vector<fs::path> sorted(const fs::path& folder) {
  std::vector<fs::path> files;
  for (const auto& entry : fs::directory_iterator(folder)) files.push_back(entry.path());
  std::sort(files.begin(), files.end());
  return files;
}

/// @brief The motion matcher on two views cut out of each photo, one movement apart.
void motionCrops(const fs::path& folder) {
  // the margin holds the largest movement
  constexpr int mx = 100, my = 60;
  constexpr double noise = 5;
  // the movement the matcher is told, from the previous view to the new one
  const std::vector<std::pair<std::string, std::vector<std::pair<int, int>>>> movements = {
      {"20 px, four directions", {{20, 0}, {-20, 0}, {0, 20}, {0, -20}}},
      {"(-100, -60) px", {{-100, -60}}},
      {"(100, 60) px", {{100, 60}}},
      {"(100, -60) px", {{100, -60}}},
      {"(-100, 60) px", {{-100, 60}}},
  };
  std::printf("| Movement | Photos | Stopped | Matches | Right | Precision |\n");
  std::printf("| --- | ---: | ---: | ---: | ---: | ---: |\n");
  for (const auto& [name, moves] : movements) {
    scores.clear();
    std::size_t photos = 0, stopped = 0;
    for (const auto& file : sorted(folder)) {
      if (file.extension() != ".jpg" && file.extension() != ".png") continue;
      const cv::Mat img = cv::imread(file.string(), cv::IMREAD_GRAYSCALE);
      ++photos;
      cv::RNG rng(photos);
      const auto view = [&](int x, int y) {
        cv::Mat crop;
        img(cv::Rect(x, y, img.cols - 2 * mx, img.rows - 2 * my)).convertTo(crop, CV_32F);
        cv::Mat grain(crop.size(), CV_32F);
        rng.fill(grain, cv::RNG::NORMAL, 0, noise);
        cv::Mat out;
        cv::Mat(crop + grain).convertTo(out, CV_8U);
        return detect(out);
      };
      bool failed = false;
      for (const auto& [mvx, mvy] : moves) {
        // the new view and the previous one, in which everything lies (dx, dy) farther
        const int dx = -mvx, dy = -mvy;
        const View a = view(mx, my), b = view(mx - dx, my - dy);
        const cv::Matx33d h(1, 0, dx, 0, 1, dy, 0, 0, 1);
        const auto right = groundTruth(a, b, &byHomography, &h);
        try {
          motion(name, a, b, right, {static_cast<FT>(mvx), static_cast<FT>(mvy)}, -1);
        } catch (const std::exception&) {
          failed = true;
        }
      }
      stopped += failed ? 1 : 0;
    }
    const Score s = scores["motion"][name];
    std::printf("| %s | %zu | %zu | %ld | %ld | %.3f |\n", name.c_str(), photos, stopped, s.matches, s.right,
                s.matches ? static_cast<double>(s.right) / static_cast<double>(s.matches) : 0.0);
  }
}

}  // namespace

int main(int argc, char** argv) {
  fs::path photos = bsds500_val(argv[0]), middlebury, disparity, crops;
  std::size_t limit = 100;
  for (int i = 1; i + 1 < argc; i += 2) {
    if (std::strcmp(argv[i], "--photos") == 0) photos = argv[i + 1];
    if (std::strcmp(argv[i], "--middlebury") == 0) middlebury = argv[i + 1];
    if (std::strcmp(argv[i], "--disparity") == 0) disparity = argv[i + 1];
    if (std::strcmp(argv[i], "--motion-crops") == 0) crops = argv[i + 1];
    if (std::strcmp(argv[i], "--limit") == 0) limit = static_cast<std::size_t>(std::atoi(argv[i + 1]));
  }
  cv::setNumThreads(1);
  if (!crops.empty()) {
    motionCrops(crops);
    return 0;
  }
  if (photos.empty() || middlebury.empty() || disparity.empty()) {
    std::fputs(
        "usage: line_matching_eval --middlebury <folder> --disparity <folder> [--photos <folder>] [--limit n]\n"
        "       line_matching_eval --motion-crops <folder>\n",
        stderr);
    return 2;
  }

  const std::vector<Change> changes = {
      {"shift small", 0, 1, 4, 2, 0}, {"shift large", 0, 1, 40, 25, 0}, {"rotate 3", 3, 1, 0, 0, 0},
      {"rotate 10", 10, 1, 0, 0, 0},  {"rotate 45", 45, 1, 0, 0, 0},    {"rotate 90", 90, 1, 0, 0, 0},
      {"scale 0.8", 0, 0.8, 0, 0, 0}, {"tilt", 0, 1, 0, 0, 0.08},
  };

  std::size_t used = 0, segments = 0;
  for (const auto& file : sorted(photos)) {
    if (file.extension() != ".jpg" && file.extension() != ".png") continue;
    if (used == limit) break;
    ++used;
    const cv::Mat img = cv::imread(file.string(), cv::IMREAD_GRAYSCALE);
    const View a = detect(img);
    segments += a.lines.size();
    for (const Change& c : changes) {
      const cv::Matx33d h = homography(c, img.size());
      cv::Mat warped;
      cv::warpPerspective(img, warped, cv::Mat(h), img.size(), cv::INTER_LINEAR, cv::BORDER_REFLECT);
      const View b = detect(warped);
      const auto right = groundTruth(a, b, &byHomography, &h);
      pairwise(c.name, a, b, right);
      rotationFilter(c.name, a, b, right);
      if (c.angle == 0 && c.scale == 1 && c.tilt == 0) {
        // the movement the matcher is told is the true one of the previous frame to the new one
        const std::pair<FT, FT> movement(static_cast<FT>(-c.dx), static_cast<FT>(-c.dy));
        motion(c.name, a, b, right, movement, -1);
        motion(c.name, a, b, right, movement, 40);
      }
    }
    std::fprintf(stderr, "photo %zu\n", used);
  }

  std::size_t pairs = 0;
  for (const auto& scene : sorted(middlebury)) {
    const cv::Mat d = readPfm(disparity / scene.filename() / "disp0GT.pfm");
    if (d.empty()) continue;
    const View a = detect(cv::imread((scene / "im0.png").string(), cv::IMREAD_GRAYSCALE));
    const View b = detect(cv::imread((scene / "im1.png").string(), cv::IMREAD_GRAYSCALE));
    const auto right = groundTruth(a, b, &byDisparity, &d);
    segments += a.lines.size() + b.lines.size();
    ++pairs;
    pairwise("stereo pairs", a, b, right);
    rotationFilter("stereo pairs", a, b, right);
    stereo("stereo pairs", a, b, right);
    std::fprintf(stderr, "scene %zu\n", pairs);
  }

  std::printf("\n%zu photos, %zu stereo pairs, %zu segments of the first views\n\n", used, pairs, segments);
  std::printf("| Matcher | Case | Matches | Right | Precision | Matchable lines found | ms per pair |\n");
  std::printf("| --- | --- | ---: | ---: | ---: | ---: | ---: |\n");
  for (const auto& [matcher, cases] : scores) {
    for (const auto& [name, s] : cases) {
      std::printf("| %s | %s | %ld | %ld | %.3f | %.3f | %.1f |\n", matcher.c_str(), name.c_str(), s.matches, s.right,
                  s.matches ? static_cast<double>(s.right) / static_cast<double>(s.matches) : 0.0,
                  s.possible ? static_cast<double>(s.right) / static_cast<double>(s.possible) : 0.0,
                  s.ms / static_cast<double>(s.pairs));
    }
  }
  std::printf("\n| Case | Image pairs | Right pairs kept | Wrong pairs rejected | Wrong rotation used |\n");
  std::printf("| --- | ---: | ---: | ---: | ---: |\n");
  for (const auto& [name, s] : filterScores) {
    std::printf("| %s | %ld | %.3f | %.3f | %ld |\n", name.c_str(), s.pairs,
                static_cast<double>(s.rightKept) / static_cast<double>(std::max(1L, s.right)),
                static_cast<double>(s.wrongRejected) / static_cast<double>(std::max(1L, s.wrong)), s.wrongRotation);
  }
  return 0;
}
