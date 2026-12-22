/// @file compare_line_chains.cpp
/// @brief Compares the line chains of lib_gpu, a prototype, with LsdCC on the annotated images of a dataset

#include <algorithm/accuracy_measure.hpp>
#include <algorithm/detector_profile.hpp>
#include <algorithm/ground_truth.hpp>
#include <gpu/detail/line_chains.hpp>
#include <lsd/lsd_cc.hpp>
#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using lsfm::AccuracyMeasure;
using lsfm::AccuracyResult;
using lsfm::LsdCC;
using lsfm::detail::ChainSettings;
using Segments = std::vector<lsfm::LineSegment<double>>;

/// @brief What the command line asks for.
struct Arguments {
  std::string ground_truth{};  ///< @brief The CSV file of annotated segments
  std::string images{};        ///< @brief The folder of the images it names
  double radius = 10;          ///< @brief The mean end point distance up to which two segments match
};

/// @brief The matches of one detector over all images, pooled.
struct Pooled {
  int hits = 0;           ///< @brief Annotated segments that were found
  int misses = 0;         ///< @brief Annotated segments that were not
  int extra = 0;          ///< @brief Found segments that match no annotated one
  double length = 0;      ///< @brief The summed length of the found segments
  std::size_t count = 0;  ///< @brief The number of found segments

  void add(const Segments& found, const Segments& annotated, double radius) {
    const AccuracyResult result = AccuracyMeasure<double>(radius).evaluate(found, annotated);
    hits += result.true_positives;
    misses += result.false_negatives;
    extra += result.false_positives;
    count += found.size();
    for (const auto& segment : found) length += segment.length();
  }

  double precision() const { return hits + extra > 0 ? static_cast<double>(hits) / (hits + extra) : 0; }
  double recall() const { return hits + misses > 0 ? static_cast<double>(hits) / (hits + misses) : 0; }
  double f1() const {
    const double sum = precision() + recall();
    return sum > 0 ? 2 * precision() * recall() / sum : 0;
  }
};

void print_usage(std::ostream& out) {
  out << "Usage: compare_line_chains --ground-truth CSV --images DIR [--radius PIXELS]\n"
         "\n"
         "Compares the segments of the line chains with those of LsdCC, both with LsdCC's default parameters and with\n"
         "the ones DetectorProfile adapts to each image, on the images a ground truth file annotates.\n"
         "\n"
         "  --ground-truth  the CSV file, such as resources/datasets/ground_truth/york_urban_gt.csv, which\n"
         "                  tools/scripts/setup_york_urban.sh writes\n"
         "  --images        the folder of its images\n"
         "  --radius        the mean end point distance up to which two segments match, 10 by default\n";
}

Arguments parse(int argc, char** argv) {
  Arguments arguments;
  for (int i = 1; i < argc; ++i) {
    const std::string name = argv[i];
    if (i + 1 == argc) throw std::invalid_argument(name + " needs a value");
    const std::string value = argv[++i];
    if (name == "--ground-truth") {
      arguments.ground_truth = value;
    } else if (name == "--images") {
      arguments.images = value;
    } else if (name == "--radius") {
      arguments.radius = std::stod(value);
    } else {
      throw std::invalid_argument("unknown option " + name);
    }
  }
  if (arguments.ground_truth.empty() || arguments.images.empty()) {
    throw std::invalid_argument("--ground-truth and --images are needed");
  }
  return arguments;
}

template <class FT>
Segments as_double(const std::vector<lsfm::LineSegment<FT>>& segments) {
  return Segments(segments.begin(), segments.end());
}

void print_row(const std::string& name, const Pooled& pooled, const Pooled& agreement, std::size_t images) {
  const auto n = static_cast<double>(images);
  std::cout << std::left << std::setw(24) << name << std::right << std::fixed << std::setprecision(4) << std::setw(9)
            << pooled.precision() << std::setw(9) << pooled.recall() << std::setw(9) << pooled.f1()
            << std::setprecision(1) << std::setw(10) << static_cast<double>(pooled.count) / n << std::setw(10)
            << pooled.length / n << std::setprecision(3) << std::setw(9) << agreement.recall() << "\n";
}

int compare(const Arguments& arguments) {
  const auto entries = lsfm::GroundTruthLoader::load_csv(arguments.ground_truth);
  // Segments of the two detectors match at a tighter distance than those a person drew.
  constexpr double kSameSegment = 2;
  constexpr int kLargestKernel = 5;
  std::cout << "parameters and detector  precision   recall       F1  segments   length  as LsdCC\n";
  for (const bool adaptive : {false, true}) {
    Pooled cc;
    Pooled no_gaps;
    Pooled chains;
    Pooled no_gaps_agreement;
    Pooled chains_agreement;
    Pooled self;
    for (const auto& entry : entries) {
      const std::string path = arguments.images + "/" + entry.image_name;
      const cv::Mat image = cv::imread(path, cv::IMREAD_GRAYSCALE);
      if (image.empty()) throw std::runtime_error("cannot read " + path);

      LsdCC<double> detector;
      if (adaptive) lsfm::DetectorProfile::from_image(image).apply(detector, lsfm::DetectorId::LSD_CC);
      // A Sobel kernel of 7 taps overflows the integers of the non-maximum suppression, for either detector.
      const int kernel_size = std::min(detector.value("grad_kernel_size").getInt(), kLargestKernel);
      detector.value("grad_kernel_size", kernel_size);
      detector.detect(image);
      const Segments expected = as_double(detector.lineSegments());

      ChainSettings settings;
      settings.low = detector.value("nms_th_low").get<float>();
      settings.high = detector.value("nms_th_high").get<float>();
      settings.kernel_size = kernel_size;
      settings.min_pixels = detector.minPixels();
      settings.error_distance = static_cast<float>(detector.distance());
      const Segments found =
          as_double(lsfm::detail::to_line_segments<double>(lsfm::detail::detect_line_chains(image, settings)));

      // What LsdCC gives without the gap search, which the chains do not have.
      detector.maxGap(0);
      detector.detect(image);
      const Segments without = as_double(detector.lineSegments());

      cc.add(expected, entry.segments, arguments.radius);
      no_gaps.add(without, entry.segments, arguments.radius);
      chains.add(found, entry.segments, arguments.radius);
      self.add(expected, expected, kSameSegment);
      no_gaps_agreement.add(without, expected, kSameSegment);
      chains_agreement.add(found, expected, kSameSegment);
    }
    const std::string strategy = adaptive ? "adaptive  " : "default   ";
    print_row(strategy + "LsdCC", cc, self, entries.size());
    print_row(strategy + "LsdCC, no gaps", no_gaps, no_gaps_agreement, entries.size());
    print_row(strategy + "line chains", chains, chains_agreement, entries.size());
  }
  return EXIT_SUCCESS;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc == 2 && std::string(argv[1]) == "--help") {
    print_usage(std::cout);
    return EXIT_SUCCESS;
  }
  try {
    return compare(parse(argc, argv));
  } catch (const std::exception& error) {
    std::cerr << "compare_line_chains: " << error.what() << "\n";
    print_usage(std::cerr);
    return EXIT_FAILURE;
  }
}
