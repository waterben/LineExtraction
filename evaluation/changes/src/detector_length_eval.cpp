/// @file detector_length_eval.cpp
/// @brief How much of an image's lines the Hough, the Ld and the EL detectors find.
///
/// Usage: detector_length_eval <image>...
///        detector_length_eval --truth <ground_truth.csv> <image folder>
///
/// For images alone it prints the segments of each detector and their total length. With ground truth it
/// adds, over all images of the file, the share of the detected length that lies on a marked line
/// (precision), the share of the marked length that is detected (recall) and their harmonic mean, by
/// `CoverageMeasure`. Every detector runs with its default settings.
///
/// It uses public classes alone, so it builds against an older commit of the library too, with the two
/// headers of the measure from this checkout.

#include <algorithm/accuracy_measure.hpp>
#include <algorithm/ground_truth.hpp>
#include <lsd/lsd_el.hpp>
#include <lsd/lsd_hcv.hpp>
#include <lsd/lsd_ld.hpp>
#include <opencv2/imgcodecs.hpp>

#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace {

using Segments = std::vector<lsfm::LineSegment<double>>;

struct Detector {
  const char* name;
  std::unique_ptr<lsfm::LsdBase<double>> lsd;
};

std::vector<Detector> detectors() {
  std::vector<Detector> all;
  const auto add = [&all](const char* name, std::unique_ptr<lsfm::LsdBase<double>> lsd) {
    all.push_back({name, std::move(lsd)});
  };
  add("LsdHough", std::make_unique<lsfm::LsdHough<double>>());
  add("LsdHough, direction map",
      std::make_unique<lsfm::LsdHough<double>>(0.004, 0.012, 10, 3, lsfm::LD_TRACER_DIRMAP));
  add("LsdHoughP", std::make_unique<lsfm::LsdHoughP<double>>());
  add("LsdEL", std::make_unique<lsfm::LsdEL<double>>());
  add("LsdEL with the test against chance",
      std::make_unique<lsfm::LsdEL<double>>(0.004, 0.012, 10, 2.0, 5, 0.0, lsfm::EL_USE_NFA));
  return all;
}

Segments detect(lsfm::LsdBase<double>& lsd, const std::string& path) {
  const cv::Mat image = cv::imread(path, cv::IMREAD_GRAYSCALE);
  if (image.empty()) {
    std::fprintf(stderr, "cannot read %s\n", path.c_str());
    std::exit(1);
  }
  lsd.detect(image);
  return lsd.lineSegments();
}

double length(const Segments& segments) {
  double sum = 0;
  for (const auto& s : segments) sum += static_cast<double>(s.length());
  return sum;
}

}  // namespace

int main(int argc, char** argv) {
  const bool scored = argc == 4 && std::strcmp(argv[1], "--truth") == 0;
  if (argc < 2 || (!scored && argv[1][0] == '-')) {
    std::fprintf(stderr, "usage: %s <image>...\n       %s --truth <ground_truth.csv> <image folder>\n", argv[0],
                 argv[0]);
    return 2;
  }

  if (!scored) {
    std::printf("| Image | Detector | Segments | Total length, px |\n| --- | --- | ---: | ---: |\n");
    for (int i = 1; i != argc; ++i) {
      const std::string path = argv[i];
      for (auto& d : detectors()) {
        const Segments found = detect(*d.lsd, path);
        std::printf("| %s | %s | %zu | %.0f |\n", path.substr(path.find_last_of('/') + 1).c_str(), d.name,
                    found.size(), length(found));
      }
    }
    return 0;
  }

  const auto truth = lsfm::GroundTruthLoader::load_csv(argv[2]);
  if (truth.empty()) {
    std::fprintf(stderr, "no ground truth in %s\n", argv[2]);
    return 1;
  }
  std::printf("%zu images\n\n", truth.size());
  std::printf("| Detector | Segments | Total length, px | Precision | Recall | F1 |\n");
  std::printf("| --- | ---: | ---: | ---: | ---: | ---: |\n");
  const lsfm::CoverageMeasure<double> measure;
  for (auto& d : detectors()) {
    std::size_t segments = 0;
    double detected = 0, detected_covered = 0, marked = 0, marked_covered = 0;
    for (const auto& entry : truth) {
      const Segments found = detect(*d.lsd, std::string(argv[3]) + "/" + entry.image_name);
      const lsfm::CoverageResult r = measure.evaluate(found, entry.segments);
      segments += found.size();
      detected += r.detected_length;
      detected_covered += r.detected_covered;
      marked += r.truth_length;
      marked_covered += r.truth_covered;
    }
    const double precision = detected_covered / detected, recall = marked_covered / marked;
    std::printf("| %s | %zu | %.0f | %.3f | %.3f | %.3f |\n", d.name, segments, detected, precision, recall,
                2 * precision * recall / (precision + recall));
  }
  return 0;
}
