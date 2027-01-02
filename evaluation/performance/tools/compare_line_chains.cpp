/// @file compare_line_chains.cpp
/// @brief Compares the line chains of lib_gpu with LsdCC: their segments on the annotated images of a
/// dataset, or their times on synthetic frames, on a CUDA device too where there is one

#include "evaluation/performance/support/parallel_bands.hpp"
#include "evaluation/performance/support/providers.hpp"
#include <algorithm/accuracy_measure.hpp>
#include <algorithm/detector_profile.hpp>
#include <algorithm/ground_truth.hpp>
#include <gpu/detail/device_line_chains.hpp>
#include <gpu/detail/line_chains.hpp>
#include <lsd/lsd_cc.hpp>
#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using lsfm::AccuracyMeasure;
using lsfm::AccuracyResult;
using lsfm::LsdCC;
using lsfm::detail::ChainSettings;
using lsfm::detail::ChainTimes;
using lsfm::detail::DeviceLineChains;
using lsfm::detail::LineChains;
using Segments = std::vector<lsfm::LineSegment<double>>;

/// @brief What the command line asks for.
struct Arguments {
  std::string ground_truth{};  ///< @brief The CSV file of annotated segments
  std::string images{};        ///< @brief The folder of the images it names
  double radius = 10;          ///< @brief The mean end point distance up to which two segments match
  int time_runs = 0;           ///< @brief How often every detector is timed; 0 compares segments instead
};

/// @brief The line chains with one choice of what `LsdCC` has too.
struct Variant {
  const char* name;
  bool gaps;         ///< @brief Whether they search gaps as wide as `LsdCC`'s, else none
  bool corner_rule;  ///< @brief Whether both detectors use the corner rule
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
         "       compare_line_chains --time RUNS\n"
         "\n"
         "Compares the segments of the line chains with those of LsdCC, both with LsdCC's default parameters and with\n"
         "the ones DetectorProfile adapts to each image, on the images a ground truth file annotates; then without the "
         "gap\n"
         "search the adapted parameters ask for, and with the corner rule.\n"
         "\n"
         "  --ground-truth  the CSV file, such as resources/datasets/ground_truth/york_urban_gt.csv, which\n"
         "                  tools/scripts/setup_york_urban.sh writes\n"
         "  --images        the folder of its images\n"
         "  --radius        the mean end point distance up to which two segments match, 10 by default\n"
         "  --time          instead of comparing segments, time the detectors with their default parameters this often "
         "on\n"
         "                  synthetic frames of 1920x1080 and 3840x2160, and print the medians; on CUDA device 0 too,\n"
         "                  where there is one\n";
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
    } else if (name == "--time") {
      arguments.time_runs = std::stoi(value);
      if (arguments.time_runs < 1) throw std::invalid_argument("--time needs at least one run");
    } else {
      throw std::invalid_argument("unknown option " + name);
    }
  }
  if (arguments.time_runs > 0) return arguments;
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
  std::cout << std::left << std::setw(32) << name << std::right << std::fixed << std::setprecision(4) << std::setw(9)
            << pooled.precision() << std::setw(9) << pooled.recall() << std::setw(9) << pooled.f1()
            << std::setprecision(1) << std::setw(10) << static_cast<double>(pooled.count) / n << std::setw(10)
            << pooled.length / n << std::setprecision(3) << std::setw(9) << agreement.recall() << "\n";
}

int compare(const Arguments& arguments) {
  const auto entries = lsfm::GroundTruthLoader::load_csv(arguments.ground_truth);
  // Segments of the two detectors match at a tighter distance than those a person drew.
  constexpr double kSameSegment = 2;
  std::cout << "parameters and detector          precision   recall       F1  segments   length  as LsdCC\n";
  const std::vector<Variant> variants{{"", true, false}, {", no gaps", false, false}, {", corner rule", true, true}};
  for (const bool adaptive : {false, true}) {
    // For each variant what LsdCC finds, then what the chains find.
    std::vector<Pooled> matches(2 * variants.size());
    std::vector<Pooled> agreement(2 * variants.size());
    for (const auto& entry : entries) {
      const std::string path = arguments.images + "/" + entry.image_name;
      const cv::Mat image = cv::imread(path, cv::IMREAD_GRAYSCALE);
      if (image.empty()) throw std::runtime_error("cannot read " + path);

      LsdCC<double> detector;
      if (adaptive) lsfm::DetectorProfile::from_image(image).apply(detector, lsfm::DetectorId::LSD_CC);
      const int max_gap = detector.maxGap();
      detector.detect(image);
      const Segments expected = as_double(detector.lineSegments());

      ChainSettings settings;
      settings.low = detector.value("nms_th_low").get<float>();
      settings.high = detector.value("nms_th_high").get<float>();
      settings.kernel_size = detector.value("grad_kernel_size").getInt();
      settings.min_pixels = detector.minPixels();
      settings.error_distance = static_cast<float>(detector.distance());
      for (std::size_t v = 0; v < variants.size(); ++v) {
        settings.max_gap = variants[v].gaps ? max_gap : 0;
        settings.corner_rule = variants[v].corner_rule;
        detector.maxGap(settings.max_gap);
        detector.flags(settings.corner_rule ? lsfm::CC_CORNER_RULE : 0);
        detector.detect(image);
        const Segments walked = as_double(detector.lineSegments());
        const Segments linked =
            as_double(lsfm::detail::to_line_segments<double>(lsfm::detail::detect_line_chains(image, settings)));
        matches[2 * v].add(walked, entry.segments, arguments.radius);
        matches[2 * v + 1].add(linked, entry.segments, arguments.radius);
        agreement[2 * v].add(walked, expected, kSameSegment);
        agreement[2 * v + 1].add(linked, expected, kSameSegment);
      }
    }
    const std::string strategy = adaptive ? "adaptive  " : "default   ";
    for (std::size_t v = 0; v < variants.size(); ++v) {
      print_row(strategy + "LsdCC" + variants[v].name, matches[2 * v], agreement[2 * v], entries.size());
      print_row(strategy + "chains" + variants[v].name, matches[2 * v + 1], agreement[2 * v + 1], entries.size());
    }
  }
  return EXIT_SUCCESS;
}

/// @brief The median of some times.
double median(std::vector<double> times) {
  const auto middle = times.begin() + static_cast<std::ptrdiff_t>(times.size() / 2);
  std::nth_element(times.begin(), middle, times.end());
  return *middle;
}

/// @brief The median time of a call in milliseconds, after one call that is not timed.
template <class Call>
double time_call(int runs, const Call& call) {
  std::vector<double> times;
  call();
  for (int run = 0; run < runs; ++run) {
    const auto start = std::chrono::steady_clock::now();
    call();
    times.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count());
  }
  return median(times);
}

std::unique_ptr<DeviceLineChains> make_device() {
  try {
    return std::make_unique<DeviceLineChains>(0);
  } catch (const std::out_of_range& error) {
    std::cout << "no device times: " << error.what() << "\n";
    return nullptr;
  }
}

/// @brief Refuse to time a device that does not find what the CPU finds. With fast-math the CPU rounds differently, so
/// a point right on the error distance may split a segment on one of them alone: those are counted and printed, and
/// refused above two and one in a hundred.
void check_same(const LineChains& device, const LineChains& reference) {
  bool same = device.points == reference.points && device.chains == reference.chains;
#if defined(LSFM_FAST_MATH)
  std::size_t shared = 0;
  auto next = device.segments.begin();
  for (const auto& segment : reference.segments) {
    while (next != device.segments.end() && next->range.begin < segment.range.begin) ++next;
    if (next != device.segments.end() && next->range == segment.range) ++shared;
  }
  const std::size_t alone = device.segments.size() + reference.segments.size() - 2 * shared;
  if (alone != 0) std::cout << "  segments found by the CPU or the device alone: " << alone << "\n";
  same = same && alone <= 2 + reference.segments.size() / 100;
#else
  same = same && device.segments.size() == reference.segments.size();
  for (std::size_t i = 0; same && i < device.segments.size(); ++i) {
    same = device.segments[i].range == reference.segments[i].range;
  }
#endif
  if (!same) throw std::runtime_error("the device does not find the segments of the CPU");
}

/// @brief The default settings with a gap search and the corner rule.
ChainSettings joined_and_cut() {
  ChainSettings settings;
  settings.max_gap = 3;
  settings.corner_rule = true;
  return settings;
}

void time_device(DeviceLineChains& device, const cv::Mat& frame, const LineChains& reference, int runs) {
  const ChainSettings settings;
  check_same(device.detect(frame, settings), reference);
  std::cout << "  line chains, device        "
            << time_call(runs, [&] { static_cast<void>(device.detect(frame, settings)); }) << "\n";

  const ChainSettings more = joined_and_cut();
  check_same(device.detect(frame, more), lsfm::detail::detect_line_chains(frame, more));
  std::cout << "    gaps of 3, corner rule   "
            << time_call(runs, [&] { static_cast<void>(device.detect(frame, more)); }) << "\n";

  std::vector<ChainTimes> stages(static_cast<std::size_t>(runs));
  for (ChainTimes& times : stages) static_cast<void>(device.detect(frame, settings, &times));
  const std::vector<std::pair<const char*, double ChainTimes::*>> names{{"edges", &ChainTimes::edges},
                                                                        {"link", &ChainTimes::link},
                                                                        {"split", &ChainTimes::split},
                                                                        {"fit", &ChainTimes::fit},
                                                                        {"download", &ChainTimes::download}};
  for (const auto& [name, stage] : names) {
    std::vector<double> times;
    for (const ChainTimes& run : stages) times.push_back(run.*stage);
    std::cout << "    " << std::left << std::setw(25) << name << median(times) << "\n";
  }
}

int time_detectors(int runs) {
  const std::unique_ptr<DeviceLineChains> device = make_device();
  std::cout << std::fixed << std::setprecision(2);
  for (const cv::Size size : {cv::Size(1920, 1080), cv::Size(3840, 2160)}) {
    const cv::Mat frame = lsfm::perf::syntheticFrame(size);
    const ChainSettings settings;
    const LineChains reference = lsfm::detail::detect_line_chains(frame, settings);
    LsdCC<float> detector;
    std::cout << size.width << "x" << size.height << ", " << reference.points.size() << " points in "
              << reference.chains.size() << " chains and " << reference.segments.size() << " segments, median of "
              << runs << " runs in ms\n";
    std::cout << "  LsdCC                      " << time_call(runs, [&] { detector.detect(frame); }) << "\n";
    std::cout << "  line chains, all threads   "
              << time_call(runs, [&] { static_cast<void>(lsfm::detail::detect_line_chains(frame, settings)); }) << "\n";
    std::cout << "    gaps of 3, corner rule   "
              << time_call(runs, [&] { static_cast<void>(lsfm::detail::detect_line_chains(frame, joined_and_cut())); })
              << "\n";
    std::cout << "    edges                    "
              << time_call(runs, [&] { static_cast<void>(lsfm::detail::find_edges(frame, settings)); }) << "\n";
    {
      const lsfm::perf::SingleThreadScope one_thread;
      std::cout << "  line chains, one thread    "
                << time_call(runs, [&] { static_cast<void>(lsfm::detail::detect_line_chains(frame, settings)); })
                << "\n";
    }
    if (device) time_device(*device, frame, reference, runs);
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
    const Arguments arguments = parse(argc, argv);
    return arguments.time_runs > 0 ? time_detectors(arguments.time_runs) : compare(arguments);
  } catch (const std::exception& error) {
    std::cerr << "compare_line_chains: " << error.what() << "\n";
    print_usage(std::cerr);
    return EXIT_FAILURE;
  }
}
