/// @file color_gradient_eval.cpp
/// @brief What reading all color channels gains over the gray image, for the detectors that take another gradient.
///
/// Each detector runs with its shipped "balanced" preset three times: on the gray image with `SobelDerivative`,
/// on the color image with `ColorSobelDerivative`, and on the color image with both thresholds raised until it
/// returns as many lines as on gray, so that the two can be compared at the same amount of output. The scores
/// are those of `CoverageMeasure`, the mean over the images, as in the detector scores.
///
///     color_gradient_eval --truth <ground truth.csv> --images <folder> --presets <lsd_presets.json>

#include <algorithm/accuracy_measure.hpp>
#include <lsd/lsd_cc.hpp>
#include <lsd/lsd_cp.hpp>
#include <lsd/lsd_el.hpp>
#include <lsd/lsd_ep.hpp>
#include <opencv2/imgcodecs.hpp>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace lsfm;

namespace {

using FT = float;
using Segments = std::vector<LineSegment<FT>>;
template <template <class, class> class Derivative>
using Gradient = DerivativeGradient<uchar, short, int, FT, Derivative, QuadraticMagnitude>;
using GrayGradient = Gradient<SobelDerivative>;
using ColorGradient = Gradient<ColorSobelDerivative>;

template <class Grad>
using Source = EdgeSourceGRAD<Grad, NonMaximaSuppression<short, int, FT>>;

struct Photo {
  cv::Mat gray, color;
  Segments truth;
};

struct Score {
  double precision = 0, recall = 0, f1 = 0, lines = 0, ms = 0;
};

/// @brief Run a detector over the photos with the preset, its thresholds scaled.
template <class Detector>
Score run(const cv::FileNode& params, const std::vector<Photo>& photos, bool color, double scale) {
  Detector detector;
  for (const auto& node : params) {
    const std::string name = node.name();
    if (name.rfind("nms_th", 0) == 0)
      detector.value(name, static_cast<double>(node) * scale);
    else if (node.isInt())
      detector.value(name, static_cast<int>(node));
    else
      detector.value(name, static_cast<double>(node));
  }
  const CoverageMeasure<FT> measure;
  Score sum;
  for (const Photo& p : photos) {
    const auto start = std::chrono::steady_clock::now();
    detector.detect(color ? p.color : p.gray);
    const Segments lines = detector.lineSegments();
    sum.ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    const CoverageResult r = measure.evaluate(lines, p.truth);
    sum.precision += r.precision;
    sum.recall += r.recall;
    sum.f1 += r.f1;
    sum.lines += static_cast<double>(lines.size());
  }
  const double n = static_cast<double>(photos.size());
  return {sum.precision / n, sum.recall / n, sum.f1 / n, sum.lines / n, sum.ms / n};
}

void print(const char* detector, const char* gradient, const Score& s, double scale) {
  std::printf("| %s | %s | %.2f | %.3f | %.3f | %.3f | %.0f | %.1f |\n", detector, gradient, scale, s.precision,
              s.recall, s.f1, s.lines, s.ms);
}

template <class Gray, class Color>
void compare(const char* name, const cv::FileNode& params, const std::vector<Photo>& photos) {
  const Score gray = run<Gray>(params, photos, false, 1);
  print(name, "gray", gray, 1);
  print(name, "color", run<Color>(params, photos, true, 1), 1);
  // the factor on the thresholds that gives the number of lines of gray
  double low = 0.5, high = 4;
  Score same;
  double scale = 1;
  for (int i = 0; i != 10; ++i) {
    scale = (low + high) / 2;
    same = run<Color>(params, photos, true, scale);
    if (same.lines > gray.lines)
      low = scale;
    else
      high = scale;
  }
  print(name, "color, as many lines", same, scale);
}

std::vector<Photo> load(const std::string& truth, const std::string& folder) {
  std::ifstream in(truth);
  std::string row;
  std::getline(in, row);  // the header
  std::map<std::string, Segments> lines;
  while (std::getline(in, row)) {
    std::stringstream cells(row);
    std::string name, cell;
    std::getline(cells, name, ',');
    FT v[4] = {};
    for (FT& value : v) {
      std::getline(cells, cell, ',');
      value = std::stof(cell);
    }
    lines[name].push_back(LineSegment<FT>(Vec2<FT>(v[0], v[1]), Vec2<FT>(v[2], v[3])));
  }
  std::vector<Photo> photos;
  for (const auto& [name, segments] : lines) {
    const std::string path = folder + "/" + name;
    Photo p{cv::imread(path, cv::IMREAD_GRAYSCALE), cv::imread(path, cv::IMREAD_COLOR), segments};
    if (!p.gray.empty()) photos.push_back(p);
  }
  return photos;
}

}  // namespace

int main(int argc, char** argv) {
  std::string truth, images, presets;
  for (int i = 1; i + 1 < argc; i += 2) {
    if (std::strcmp(argv[i], "--truth") == 0) truth = argv[i + 1];
    if (std::strcmp(argv[i], "--images") == 0) images = argv[i + 1];
    if (std::strcmp(argv[i], "--presets") == 0) presets = argv[i + 1];
  }
  const std::vector<Photo> photos = load(truth, images);
  const cv::FileStorage file(presets, cv::FileStorage::READ);
  if (photos.empty() || !file.isOpened()) {
    std::fputs("usage: color_gradient_eval --truth <csv> --images <folder> --presets <json>\n", stderr);
    return 2;
  }
  cv::setNumThreads(1);
  const auto preset = [&file](const char* name) { return file["detectors"][name]["balanced"]["params"]; };

  std::printf("%zu images\n\n", photos.size());
  std::printf("| Detector | Gradient | Threshold factor | P | R | F1 | Lines per image | ms per image |\n");
  std::printf("| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |\n");
  compare<LsdCC<FT, Vec2, Vec2<int>, GrayGradient>, LsdCC<FT, Vec2, Vec2<int>, ColorGradient>>("LsdCC", preset("LsdCC"),
                                                                                               photos);
  compare<LsdCP<FT, Vec2, Vec2<int>, GrayGradient>, LsdCP<FT, Vec2, Vec2<int>, ColorGradient>>("LsdCP", preset("LsdCP"),
                                                                                               photos);
  compare<LsdEL<FT, Vec2, Vec2<int>, Source<GrayGradient>>, LsdEL<FT, Vec2, Vec2<int>, Source<ColorGradient>>>(
      "LsdEL", preset("LsdEL"), photos);
  compare<LsdEP<FT, Vec2, true, Vec2<int>, Source<GrayGradient>>,
          LsdEP<FT, Vec2, true, Vec2<int>, Source<ColorGradient>>>("LsdEP", preset("LsdEP"), photos);
  return 0;
}
