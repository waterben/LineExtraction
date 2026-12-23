//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include <gpu/calibrate.hpp>
#include <gpu/detail/stroke_image.hpp>
#include <gpu/edge_source.hpp>
#include <gpu/lbd.hpp>
#include <gpu/line_filter.hpp>
#include <gpu/line_matcher.hpp>
#include <gpu/lr_descriptor.hpp>
#include <gpu/lsd_chains.hpp>
#include <gpu/matcher.hpp>

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <ostream>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace lsfm {

namespace {

constexpr int kWarmupPasses = 2;

/// @brief The largest descriptor count the command accepts: the CPU matcher holds 16 bytes per pair, 6.4 GB at it.
constexpr int kMaxMatchingCount = 20000;

GradientSpec spec_of(GradientKind kind, int kernel_size) {
  GradientSpec spec;
  spec.kind = kind;
  spec.kernel_size = kernel_size;
  return spec;
}

/// @brief What a calibration times once its arguments are checked.
struct CheckedRequest {
  std::vector<cv::Size> sizes{};
  CudaDevice device{};
};

/// @brief Check the repetitions and read the device, which every calibration needs.
CudaDevice checked_device(const CalibrationRequest& request, const CalibrationHost& host) {
  if (request.repetitions < 1) throw std::invalid_argument("the number of repetitions must be at least 1");
  const std::optional<CudaDevice> device = host.device ? host.device(request.device) : std::nullopt;
  if (!device || !device->compatible) {
    throw std::runtime_error("no usable CUDA device " + std::to_string(request.device) + " to calibrate");
  }
  return *device;
}

/// @brief Check the arguments the calibrations over image sizes share and read the device.
CheckedRequest check_request(const CalibrationRequest& request, const CalibrationHost& host) {
  CheckedRequest checked;
  checked.sizes = request.sizes.empty() ? default_calibration_sizes() : request.sizes;
  std::set<long long> pixels;
  for (const cv::Size& size : checked.sizes) {
    const long long count = static_cast<long long>(size.width) * size.height;
    if (count < 1) throw std::invalid_argument("an image size has no pixels");
    if (!pixels.insert(count).second) {
      throw std::invalid_argument("two image sizes have " + std::to_string(count) +
                                  " pixels; a calibration keeps one sample for each number of pixels");
    }
  }

  checked.device = checked_device(request, host);
  return checked;
}

/// @brief Check the descriptor counts of a request, or take the default ones.
std::vector<int> checked_counts(const CalibrationRequest& request) {
  const std::vector<int> counts = request.counts.empty() ? default_matching_counts() : request.counts;
  std::set<int> seen;
  for (const int count : counts) {
    if (count < 1) throw std::invalid_argument("a descriptor count must be at least 1");
    if (!seen.insert(count).second) {
      throw std::invalid_argument("the descriptor count " + std::to_string(count) + " is given twice");
    }
  }
  return counts;
}

/// @brief Refuse to add timings of one device to the calibration of another.
void require_same_device(const Calibration& calibration, const CudaDevice& device, int index) {
  if (calibration.matches(device)) return;
  throw std::invalid_argument("the calibration is of " + calibration.device().name + ", not of CUDA device " +
                              std::to_string(index) + ", " + device.name);
}

/// @brief Refuse a host that cannot time the operations asked for, before anything is timed.
template <class Timer>
void require_timer(const Timer& timer, const std::string& operations) {
  if (!timer) throw std::invalid_argument("the calibration host has no timer for the " + operations);
}

/// @brief One sample of an operation per size.
template <class Time>
std::vector<CalibrationSample> time_sizes(const std::vector<cv::Size>& sizes, const Time& time) {
  std::vector<CalibrationSample> samples;
  samples.reserve(sizes.size());
  for (const cv::Size& size : sizes) samples.push_back(time(size));
  return samples;
}

/// @brief The image the timers run on, the same for every run.
cv::Mat noise_image(const cv::Size& size) {
  cv::Mat img(size, CV_8UC1);
  cv::RNG rng(42);
  rng.fill(img, cv::RNG::UNIFORM, 0, 256);
  return img;
}

/// @brief What makes a switched operator take the CPU path or the GPU path.
struct TimerSetup {
  BackendPolicy cpu{};
  BackendPolicy cuda{};
  BackendContext usable{};
};

TimerSetup timer_setup(int device) {
  TimerSetup setup;
  setup.cpu.mode = BackendMode::kCpu;
  setup.cuda.mode = BackendMode::kCuda;
  setup.cuda.device = device;
  setup.usable.cuda_usable = true;
  return setup;
}

/// @brief One pass the way a caller with a host image runs it: process and read every result.
void run_pass(SwitchedGradient& gradient, const cv::Mat& img) {
  gradient.process(img);
  cv::Mat gx;
  cv::Mat gy;
  gradient.directionals(gx, gy);
  const cv::Mat mag = gradient.magnitude();
  const cv::Mat dir = gradient.direction();
  if (gx.empty() || gy.empty() || mag.empty() || dir.empty()) {
    throw std::runtime_error("the gradient returned an empty result");
  }
}

/// @brief One pass the way a caller with host descriptors runs it; the graph is on the host when `match` returns.
void run_pass(SwitchedMatcher& matcher, const cv::Mat& queries, const cv::Mat& candidates) {
  if (matcher.match(queries, candidates).distances.empty()) {
    throw std::runtime_error("the matcher returned an empty result");
  }
}

/// @brief The same for the LBD descriptor of host gradient images.
void run_pass(SwitchedLbd& lbd, const cv::Mat& dx, const cv::Mat& dy, const std::vector<LineSegment2f>& lines) {
  if (lbd.describe(dx, dy, lines).empty()) throw std::runtime_error("the LBD descriptor returned an empty result");
}

/// @brief The same for an edge source, of which it reads what a line detector needs.
template <class CPU>
void run_pass(SwitchedEdgeSource<CPU>& source, const cv::Mat& img) {
  source.process(img);
  static_cast<void>(source.seeds());  // may hold none, in a tiny image
  if (source.directionMap().empty() || source.magnitude().empty()) {
    throw std::runtime_error("the edge source returned an empty result");
  }
}

/// @brief The same for the left-right descriptor of host gradient images and their image.
void run_pass(SwitchedLrDescriptor& lr,
              const cv::Mat& gx,
              const cv::Mat& gy,
              const cv::Mat& img,
              const std::vector<LineSegment2f>& lines) {
  if (lr.describe(gx, gy, img, lines).empty()) {
    throw std::runtime_error("the left-right descriptor returned an empty result");
  }
}

/// @brief The same for the line chain detector, whose lines are on the host when `detect` returns.
void run_pass(LsdChains<float>& detector, const cv::Mat& img) { detector.detect(img); }

/// @brief The same for a frequency operator, which has more results.
template <class Operator>
void run_frequency_pass(Operator& op, const cv::Mat& img) {
  op.process(img);
  cv::Mat ox;
  cv::Mat oy;
  op.odd(ox, oy);
  std::vector<cv::Mat> results{ox, oy, op.even(), op.odd(), op.direction(), op.energy(), op.phase()};
  if constexpr (std::is_same_v<Operator, SwitchedPhaseCongruency>) results.push_back(op.phaseCongruency());
  if (std::any_of(results.begin(), results.end(), [](const cv::Mat& result) { return result.empty(); })) {
    throw std::runtime_error("the frequency operator returned an empty result");
  }
}

/// @brief The median time of a pass, after the warm-up passes that are not timed.
template <class Pass>
double median_ms(const Pass& pass, int repetitions) {
  for (int i = 0; i < kWarmupPasses; ++i) pass();
  std::vector<double> times;
  times.reserve(static_cast<std::size_t>(repetitions));
  for (int i = 0; i < repetitions; ++i) {
    const auto start = std::chrono::steady_clock::now();
    pass();
    const std::chrono::duration<double, std::milli> elapsed = std::chrono::steady_clock::now() - start;
    times.push_back(elapsed.count());
  }
  std::sort(times.begin(), times.end());
  return times[times.size() / 2];
}

/// @brief Random descriptors of unit length, one per row.
cv::Mat unit_descriptors(int count, int size, cv::RNG& rng) {
  cv::Mat descriptors(count, size, CV_32FC1);
  rng.fill(descriptors, cv::RNG::UNIFORM, -1.0, 1.0);
  for (int row = 0; row != count; ++row) {
    cv::Mat descriptor = descriptors.row(row);
    cv::normalize(descriptor, descriptor);
  }
  return descriptors;
}

/// @brief Lines of 20 to 180 pixels in every direction, centered in an image of the calibration's size.
std::vector<LineSegment2f> random_lines(int count, cv::RNG& rng) {
  std::vector<LineSegment2f> lines;
  lines.reserve(static_cast<std::size_t>(count));
  for (int i = 0; i != count; ++i) {
    const float x = rng.uniform(0.0F, static_cast<float>(kCalibrationLineImageWidth));
    const float y = rng.uniform(0.0F, static_cast<float>(kCalibrationLineImageHeight));
    const float half = rng.uniform(10.0F, 90.0F);
    const float angle = rng.uniform(0.0F, static_cast<float>(2.0 * CV_PI));
    const float dx = half * std::cos(angle);
    const float dy = half * std::sin(angle);
    lines.emplace_back(Vec4f(x - dx, y - dy, x + dx, y + dy));
  }
  return lines;
}

std::string size_text(const cv::Size& size) { return std::to_string(size.width) + "x" + std::to_string(size.height); }

/// @brief Refuse a pass that ran on the CPU as a time of the GPU path. Called in every pass: after a device error the
/// next image tries the device again, so a check at the end would miss a pass that fell back.
template <class Operator>
void require_device_pass(const Operator& op, const std::string& operation, const std::string& size) {
  if (op.backend() == Backend::kCuda) return;
  throw std::runtime_error("the GPU path did not run for " + operation + " at " + size + ": " + op.choice().reason);
}

/// @brief Time one frequency operator on both paths. The operators and the device memory they hold are released on
/// return, so the next one has the card to itself.
template <class Operator, class Spec>
CalibrationSample time_operator(const Spec& spec, const cv::Size& size, int repetitions, int device) {
  const cv::Mat img = noise_image(size);
  const TimerSetup setup = timer_setup(device);
  CalibrationSample sample;
  sample.pixels = static_cast<std::uint64_t>(size.area());
  {
    Operator cpu(spec, setup.cpu, setup.usable);
    sample.cpu_ms = median_ms([&] { run_frequency_pass(cpu, img); }, repetitions);
  }
  Operator gpu(spec, setup.cuda, setup.usable);
  const auto device_pass = [&] {
    run_frequency_pass(gpu, img);
    require_device_pass(gpu, gpu.operation(), size_text(size));
  };
  sample.gpu_ms = median_ms(device_pass, repetitions);
  return sample;
}

using ScharrEdgeSource =
    EdgeSourceGRAD<DerivativeGradient<uchar, short, int, float, ScharrDerivative, QuadraticMagnitude>,
                   NonMaximaSuppression<short, int, float, FastNMS8<short, int, float>>>;

/// @brief Call a function with the type of an edge source.
template <class Function>
auto with_edge_source(EdgeCalibrationSpec spec, const Function& function) {
  switch (spec) {
    case EdgeCalibrationSpec::kScharr:
      return function(std::type_identity<SwitchedEdgeSource<ScharrEdgeSource>>());
    case EdgeCalibrationSpec::kLaplace:
      return function(std::type_identity<SwitchedLaplaceEdgeSource<float>>());
    default:
      return function(std::type_identity<SwitchedSobelEdgeSource<float>>());
  }
}

template <class Source>
CalibrationSample time_edge_source(const cv::Size& size, int repetitions, int device) {
  Source cpu;
  if (std::min(size.width, size.height) <= 2 * cpu.pixelExtractor().border()) {
    throw std::runtime_error("nms_border leaves no pixel of " + size_text(size));
  }
  const cv::Mat img = noise_image(size);
  const TimerSetup setup = timer_setup(device);
  CalibrationSample sample;
  sample.pixels = static_cast<std::uint64_t>(size.area());
  cpu.policy(setup.cpu, setup.usable);
  sample.cpu_ms = median_ms([&] { run_pass(cpu, img); }, repetitions);
  Source gpu;
  gpu.policy(setup.cuda, setup.usable);
  const auto device_pass = [&] {
    run_pass(gpu, img);
    require_device_pass(gpu, gpu.operation(), size_text(size));
  };
  sample.gpu_ms = median_ms(device_pass, repetitions);
  return sample;
}

CalibrationSample time_matcher(int descriptor_size, int count, int repetitions, int device) {
  cv::RNG rng(42);
  const cv::Mat queries = unit_descriptors(count, descriptor_size, rng);
  const cv::Mat candidates = unit_descriptors(count, descriptor_size, rng);

  MatcherSpec spec;
  spec.k = kCalibrationNeighbors;
  const std::string operation = matcher_operation(descriptor_size);
  const TimerSetup setup = timer_setup(device);
  SwitchedMatcher cpu(spec, setup.cpu, setup.usable);
  SwitchedMatcher gpu(spec, setup.cuda, setup.usable);
  CalibrationSample sample;
  sample.pixels = static_cast<std::uint64_t>(count) * static_cast<std::uint64_t>(count);
  sample.cpu_ms = median_ms([&] { run_pass(cpu, queries, candidates); }, repetitions);
  const auto device_pass = [&] {
    run_pass(gpu, queries, candidates);
    require_device_pass(gpu, operation, size_text(cv::Size(count, count)));
  };
  sample.gpu_ms = median_ms(device_pass, repetitions);
  return sample;
}

/// @brief A random gradient image of the calibration's size, in the range of a Sobel derivative of an 8-bit image.
cv::Mat random_gradient(cv::RNG& rng) {
  cv::Mat gradient(kCalibrationLineImageHeight, kCalibrationLineImageWidth, CV_16SC1);
  rng.fill(gradient, cv::RNG::UNIFORM, -1020, 1021);
  return gradient;
}

CalibrationSample time_lbd(const LbdSpec& spec, int count, int repetitions, int device) {
  cv::RNG rng(42);
  const cv::Mat dx = random_gradient(rng);
  const cv::Mat dy = random_gradient(rng);
  const std::vector<LineSegment2f> lines = random_lines(count, rng);

  const std::string operation = lbd_operation(spec);
  const TimerSetup setup = timer_setup(device);
  SwitchedLbd cpu(spec, setup.cpu, setup.usable);
  SwitchedLbd gpu(spec, setup.cuda, setup.usable);
  CalibrationSample sample;
  for (const LineSegment2f& line : lines) sample.pixels += lbd_sampled_pixels(line, spec);
  sample.cpu_ms = median_ms([&] { run_pass(cpu, dx, dy, lines); }, repetitions);
  const auto device_pass = [&] {
    run_pass(gpu, dx, dy, lines);
    require_device_pass(gpu, operation, std::to_string(count) + " lines");
  };
  sample.gpu_ms = median_ms(device_pass, repetitions);
  return sample;
}

CalibrationSample time_lr(const LrSpec& spec, int count, int repetitions, int device) {
  cv::RNG rng(42);
  const cv::Mat gx = random_gradient(rng);
  const cv::Mat gy = random_gradient(rng);
  const std::vector<LineSegment2f> lines = random_lines(count, rng);
  const cv::Mat img = noise_image(gx.size());

  const std::string operation = lr_operation();
  const TimerSetup setup = timer_setup(device);
  SwitchedLrDescriptor cpu(spec, setup.cpu, setup.usable);
  SwitchedLrDescriptor gpu(spec, setup.cuda, setup.usable);
  CalibrationSample sample;
  for (const LineSegment2f& line : lines) sample.pixels += lr_sampled_positions(line, spec);
  sample.cpu_ms = median_ms([&] { run_pass(cpu, gx, gy, img, lines); }, repetitions);
  const auto device_pass = [&] {
    run_pass(gpu, gx, gy, img, lines);
    require_device_pass(gpu, operation, std::to_string(count) + " lines");
  };
  sample.gpu_ms = median_ms(device_pass, repetitions);
  return sample;
}

CalibrationSample time_lsd_chains(const cv::Size& size, int repetitions, int device) {
  const cv::Mat img = detail::stroke_image(size);
  const TimerSetup setup = timer_setup(device);
  LsdChains<float> cpu(setup.cpu, setup.usable);
  LsdChains<float> gpu(setup.cuda, setup.usable);
  CalibrationSample sample;
  sample.pixels = static_cast<std::uint64_t>(size.area());
  sample.cpu_ms = median_ms([&] { run_pass(cpu, img); }, repetitions);
  const auto device_pass = [&] {
    run_pass(gpu, img);
    require_device_pass(gpu, lsd_chains_operation(), size_text(size));
  };
  sample.gpu_ms = median_ms(device_pass, repetitions);
  return sample;
}

/// @brief Time a switched line filter or line matcher on two sets of random lines.
/// @tparam Switched The class, such as `SwitchedStereoLineFilter`.
/// @tparam Pass A function that runs it on the two sets.
template <class Switched, class Spec, class Pass>
CalibrationSample time_line_pairs(
    const Spec& spec, const std::string& operation, int count, int repetitions, int device, const Pass& pass) {
  cv::RNG rng(42);
  const std::vector<LineSegment2f> first = random_lines(count, rng);
  const std::vector<LineSegment2f> second = random_lines(count, rng);

  const TimerSetup setup = timer_setup(device);
  Switched cpu(spec, setup.cpu, setup.usable);
  Switched gpu(spec, setup.cuda, setup.usable);
  CalibrationSample sample;
  sample.pixels = static_cast<std::uint64_t>(count) * static_cast<std::uint64_t>(count);
  // The pairs are on the host when a pass returns; few lines may give none.
  sample.cpu_ms = median_ms([&] { pass(cpu, first, second); }, repetitions);
  const auto device_pass = [&] {
    pass(gpu, first, second);
    require_device_pass(gpu, operation, std::to_string(count) + " lines per side");
  };
  sample.gpu_ms = median_ms(device_pass, repetitions);
  return sample;
}

CalibrationSample time_stereo_filter(const StereoFilterSpec& spec, int count, int repetitions, int device) {
  return time_line_pairs<SwitchedStereoLineFilter>(
      spec, stereo_filter_operation(), count, repetitions, device,
      [](SwitchedStereoLineFilter& filter, const auto& left, const auto& right) { filter.candidates(left, right); });
}

CalibrationSample time_motion_filter(const MotionFilterSpec& spec, int count, int repetitions, int device) {
  return time_line_pairs<SwitchedMotionLineFilter>(
      spec, motion_filter_operation(), count, repetitions, device,
      [](SwitchedMotionLineFilter& filter, const auto& current, const auto& previous) {
        filter.candidates(current, previous, Vec2f(0.0F, 0.0F));
      });
}

/// @brief What the descriptors of the lines of an image read: random gradients and a random image.
LineImages random_line_images(cv::RNG& rng) {
  LineImages images;
  images.gx = random_gradient(rng);
  images.gy = random_gradient(rng);
  images.img.create(images.gx.size(), CV_8UC1);
  rng.fill(images.img, cv::RNG::UNIFORM, 0, 256);
  return images;
}

CalibrationSample time_stereo_matcher(const StereoMatcherSpec& spec, int count, int repetitions, int device) {
  cv::RNG rng(7);
  const LineImages left_images = random_line_images(rng);
  const LineImages right_images = random_line_images(rng);
  return time_line_pairs<SwitchedStereoLineMatcher>(
      spec, stereo_matcher_operation(), count, repetitions, device,
      [&](SwitchedStereoLineMatcher& matcher, const auto& left, const auto& right) {
        matcher.match(left_images, left, right_images, right);
      });
}

CalibrationSample time_motion_matcher(const MotionMatcherSpec& spec, int count, int repetitions, int device) {
  cv::RNG rng(7);
  const LineImages current_images = random_line_images(rng);
  const LineImages previous_images = random_line_images(rng);
  return time_line_pairs<SwitchedMotionLineMatcher>(
      spec, motion_matcher_operation(), count, repetitions, device,
      [&](SwitchedMotionLineMatcher& matcher, const auto& current, const auto& previous) {
        matcher.match(current_images, current, previous_images, previous, Vec2f(0.0F, 0.0F));
      });
}

std::optional<cv::Size> parse_size(const std::string& text) {
  const auto x = text.find('x');
  if (x == std::string::npos) return std::nullopt;
  int width = 0;
  int height = 0;
  const char* begin = text.data();
  const char* middle = begin + x;
  const char* end = begin + text.size();
  if (std::from_chars(begin, middle, width).ptr != middle || std::from_chars(middle + 1, end, height).ptr != end) {
    return std::nullopt;
  }
  if (width < 1 || height < 1 || static_cast<long long>(width) * height > 100000000LL) return std::nullopt;
  return cv::Size(width, height);
}

std::optional<int> parse_count(const std::string& text) {
  int value = 0;
  const char* end = text.data() + text.size();
  if (text.empty() || std::from_chars(text.data(), end, value).ptr != end || value < 0) return std::nullopt;
  return value;
}

std::optional<int> parse_descriptor_count(const std::string& text) {
  const std::optional<int> count = parse_count(text);
  if (!count || *count < 1 || *count > kMaxMatchingCount) return std::nullopt;
  return count;
}

/// @brief The values of a comma-separated list, or nothing where one of them does not parse.
template <class Value>
std::optional<std::vector<Value>> parse_list(const std::string& text,
                                             std::optional<Value> (*parse)(const std::string&)) {
  std::vector<Value> values;
  std::size_t start = 0;
  while (start <= text.size()) {
    const std::size_t comma = std::min(text.find(',', start), text.size());
    const std::optional<Value> value = parse(text.substr(start, comma - start));
    if (!value) return std::nullopt;
    values.push_back(*value);
    start = comma + 1;
  }
  return values;
}

/// @brief Set the field of an option's value; on a value that does not parse, say why and return false.
bool apply_option(const std::string& option,
                  const std::string& value,
                  CalibrationRequest& request,
                  std::string& path,
                  std::ostream& err) {
  if (option == "--out") {
    path = value;
  } else if (option == "--sizes") {
    auto sizes = parse_list(value, parse_size);
    if (!sizes) {
      err << "lsfm_gpu_calibrate: '" << value << "' is not a list of WxH sizes\n";
      return false;
    }
    request.sizes = std::move(*sizes);
  } else if (option == "--counts") {
    auto counts = parse_list(value, parse_descriptor_count);
    if (!counts) {
      err << "lsfm_gpu_calibrate: '" << value << "' is not a list of descriptor counts from 1 to " << kMaxMatchingCount
          << "\n";
      return false;
    }
    if (std::set<int>(counts->begin(), counts->end()).size() != counts->size()) {
      err << "lsfm_gpu_calibrate: '" << value << "' holds a descriptor count twice\n";
      return false;
    }
    request.counts = std::move(*counts);
  } else {
    const auto count = parse_count(value);
    if (!count || (option == "--repetitions" && *count < 1)) {
      err << "lsfm_gpu_calibrate: " << option << " needs a " << (option == "--device" ? "non-negative" : "positive")
          << " integer, not '" << value << "'\n";
      return false;
    }
    (option == "--device" ? request.device : request.repetitions) = *count;
  }
  return true;
}

/// @brief What the sizes of an operation count.
std::string size_unit(const std::string& operation) {
  if (operation.rfind("filter.", 0) == 0 || operation == stereo_matcher_operation() ||
      operation == motion_matcher_operation()) {
    return "line pairs";
  }
  if (operation.rfind("match.", 0) == 0) return "descriptor pairs";
  if (operation.rfind("lbd.", 0) == 0) return "sampled pixels";
  if (operation.rfind("lr.", 0) == 0) return "sampled positions";
  return "pixels";
}

/// @brief Print the device and, per operation, its crossover in the unit of its sizes.
void report(const Calibration& calibration, std::ostream& out) {
  out << "device: " << calibration.device().name << " (compute " << calibration.device().major << "."
      << calibration.device().minor << ")\n";
  for (const auto& [operation, entry] : calibration.entries()) {
    out << operation << ": ";
    if (entry.min_pixels == kNeverPixels) {
      out << "the GPU never wins at the sizes measured\n";
    } else {
      out << "the GPU wins from " << entry.min_pixels << " " << size_unit(operation) << "\n";
    }
  }
}

}  // namespace

std::vector<GradientSpec> default_calibration_specs() {
  return {spec_of(GradientKind::kSobel, 3), spec_of(GradientKind::kSobel, 7), spec_of(GradientKind::kScharr, 3),
          spec_of(GradientKind::kGaussian, 7)};
}

std::string frequency_operation(const FrequencyCalibrationSpec& spec) {
  return std::visit([](const auto& held) { return frequency_operation(held); }, spec);
}

std::vector<FrequencyCalibrationSpec> default_frequency_calibration_specs() {
  PhaseCongruencySpec sqf;
  sqf.kind = PhaseCongruencyKind::kSqf;
  return {QuadratureLgfSpec(), PhaseCongruencySpec(), sqf};
}

std::string edge_operation(EdgeCalibrationSpec spec) {
  // Asked of the CPU source, whose filters are all the name depends on.
  return with_edge_source(spec, []<class Source>(std::type_identity<Source>) {
    using Cpu = typename Source::CpuSource;
    return detail::edge_operation(detail::EdgeSourceTraits<Cpu>::filters(Cpu()));
  });
}

std::vector<EdgeCalibrationSpec> default_edge_calibration_specs() {
  return {EdgeCalibrationSpec::kSobel, EdgeCalibrationSpec::kScharr, EdgeCalibrationSpec::kLaplace};
}

std::vector<cv::Size> default_calibration_sizes() {
  return {cv::Size(160, 120),  cv::Size(320, 240),   cv::Size(480, 320),   cv::Size(640, 480),  cv::Size(1024, 768),
          cv::Size(1280, 720), cv::Size(1920, 1080), cv::Size(2560, 1440), cv::Size(3840, 2160)};
}

std::vector<int> default_matching_counts() { return {50, 100, 250, 500, 1000, 2000, 4000}; }

CalibrationHost machine_calibration_host() {
  CalibrationHost host;
  host.device = [](int index) { return cuda_device(index); };
  host.time = [](const GradientSpec& spec, const cv::Size& size, int repetitions, int device) {
    const cv::Mat img = noise_image(size);
    const TimerSetup setup = timer_setup(device);
    SwitchedGradient cpu(spec, setup.cpu, setup.usable);
    SwitchedGradient gpu(spec, setup.cuda, setup.usable);
    CalibrationSample sample;
    sample.pixels = static_cast<std::uint64_t>(size.area());
    sample.cpu_ms = median_ms([&] { run_pass(cpu, img); }, repetitions);
    const auto device_pass = [&] {
      run_pass(gpu, img);
      require_device_pass(gpu, gradient_operation(spec), size_text(size));
    };
    sample.gpu_ms = median_ms(device_pass, repetitions);
    return sample;
  };
  host.time_frequency = [](const FrequencyCalibrationSpec& spec, const cv::Size& size, int repetitions, int device) {
    if (const auto* quadrature = std::get_if<QuadratureLgfSpec>(&spec)) {
      return time_operator<SwitchedQuadratureLgf>(*quadrature, size, repetitions, device);
    }
    return time_operator<SwitchedPhaseCongruency>(std::get<PhaseCongruencySpec>(spec), size, repetitions, device);
  };
  host.time_matching = time_matcher;
  host.time_lbd = time_lbd;
  host.time_lr = time_lr;
  host.time_stereo_filter = time_stereo_filter;
  host.time_motion_filter = time_motion_filter;
  host.time_stereo_matcher = time_stereo_matcher;
  host.time_motion_matcher = time_motion_matcher;
  host.time_edges = [](EdgeCalibrationSpec spec, const cv::Size& size, int repetitions, int device) {
    return with_edge_source(spec, [&]<class Source>(std::type_identity<Source>) {
      return time_edge_source<Source>(size, repetitions, device);
    });
  };
  host.time_lsd_chains = time_lsd_chains;
  return host;
}

Calibration calibrate_gradient(const CalibrationRequest& request, const CalibrationHost& host) {
  require_timer(host.time, "gradients");
  const CheckedRequest checked = check_request(request, host);
  const std::vector<GradientSpec> specs = request.specs.empty() ? default_calibration_specs() : request.specs;

  Calibration calibration(checked.device);
  for (const GradientSpec& spec : specs) {
    const auto time = [&](const cv::Size& size) { return host.time(spec, size, request.repetitions, request.device); };
    calibration.set_samples(gradient_operation(spec), time_sizes(checked.sizes, time));
  }
  return calibration;
}

Calibration calibrate_matching(const CalibrationRequest& request, const CalibrationHost& host) {
  require_timer(host.time_matching, "matcher");
  const CudaDevice device = checked_device(request, host);
  const std::vector<int> counts = checked_counts(request);

  std::vector<CalibrationSample> samples;
  samples.reserve(counts.size());
  for (const int count : counts) {
    samples.push_back(host.time_matching(kCalibrationDescriptorSize, count, request.repetitions, request.device));
  }
  Calibration calibration(device);
  calibration.set_samples(matcher_operation(kCalibrationDescriptorSize), std::move(samples));
  return calibration;
}

void calibrate_frequency(Calibration& calibration, const CalibrationRequest& request, const CalibrationHost& host) {
  require_timer(host.time_frequency, "frequency operators");
  const CheckedRequest checked = check_request(request, host);
  require_same_device(calibration, checked.device, request.device);
  const std::vector<FrequencyCalibrationSpec> specs =
      request.frequency_specs.empty() ? default_frequency_calibration_specs() : request.frequency_specs;

  Calibration updated = calibration;
  for (const FrequencyCalibrationSpec& spec : specs) {
    const auto time = [&](const cv::Size& size) {
      return host.time_frequency(spec, size, request.repetitions, request.device);
    };
    updated.set_samples(frequency_operation(spec), time_sizes(checked.sizes, time));
  }
  calibration = std::move(updated);
}

void calibrate_edges(Calibration& calibration, const CalibrationRequest& request, const CalibrationHost& host) {
  require_timer(host.time_edges, "edge sources");
  const CheckedRequest checked = check_request(request, host);
  require_same_device(calibration, checked.device, request.device);
  const std::vector<EdgeCalibrationSpec> specs =
      request.edge_specs.empty() ? default_edge_calibration_specs() : request.edge_specs;

  Calibration updated = calibration;
  for (const EdgeCalibrationSpec spec : specs) {
    const auto time = [&](const cv::Size& size) {
      return host.time_edges(spec, size, request.repetitions, request.device);
    };
    updated.set_samples(edge_operation(spec), time_sizes(checked.sizes, time));
  }
  calibration = std::move(updated);
}

void calibrate_lbd(Calibration& calibration, const CalibrationRequest& request, const CalibrationHost& host) {
  require_timer(host.time_lbd, "LBD descriptor");
  require_same_device(calibration, checked_device(request, host), request.device);
  const LbdSpec spec;
  std::vector<CalibrationSample> samples;
  for (const int count : checked_counts(request)) {
    samples.push_back(host.time_lbd(spec, count, request.repetitions, request.device));
  }
  calibration.set_samples(lbd_operation(spec), std::move(samples));
}

void calibrate_lr(Calibration& calibration, const CalibrationRequest& request, const CalibrationHost& host) {
  require_timer(host.time_lr, "left-right descriptor");
  require_same_device(calibration, checked_device(request, host), request.device);
  const LrSpec spec;
  std::vector<CalibrationSample> samples;
  for (const int count : checked_counts(request)) {
    samples.push_back(host.time_lr(spec, count, request.repetitions, request.device));
  }
  calibration.set_samples(lr_operation(), std::move(samples));
}

void calibrate_lsd_chains(Calibration& calibration, const CalibrationRequest& request, const CalibrationHost& host) {
  require_timer(host.time_lsd_chains, "line chain detector");
  const CheckedRequest checked = check_request(request, host);
  require_same_device(calibration, checked.device, request.device);
  const auto time = [&](const cv::Size& size) {
    return host.time_lsd_chains(size, request.repetitions, request.device);
  };
  calibration.set_samples(lsd_chains_operation(), time_sizes(checked.sizes, time));
}

void calibrate_stereo_filter(Calibration& calibration, const CalibrationRequest& request, const CalibrationHost& host) {
  require_timer(host.time_stereo_filter, "stereo line filter");
  require_same_device(calibration, checked_device(request, host), request.device);
  StereoFilterSpec spec;
  spec.height = kCalibrationLineImageHeight;
  std::vector<CalibrationSample> samples;
  for (const int count : checked_counts(request)) {
    samples.push_back(host.time_stereo_filter(spec, count, request.repetitions, request.device));
  }
  calibration.set_samples(stereo_filter_operation(), std::move(samples));
}

void calibrate_motion_filter(Calibration& calibration, const CalibrationRequest& request, const CalibrationHost& host) {
  require_timer(host.time_motion_filter, "motion line filter");
  require_same_device(calibration, checked_device(request, host), request.device);
  MotionFilterSpec spec;
  spec.width = kCalibrationLineImageWidth;
  spec.height = kCalibrationLineImageHeight;
  std::vector<CalibrationSample> samples;
  for (const int count : checked_counts(request)) {
    samples.push_back(host.time_motion_filter(spec, count, request.repetitions, request.device));
  }
  calibration.set_samples(motion_filter_operation(), std::move(samples));
}

void calibrate_stereo_matcher(Calibration& calibration,
                              const CalibrationRequest& request,
                              const CalibrationHost& host) {
  require_timer(host.time_stereo_matcher, "stereo line matcher");
  require_same_device(calibration, checked_device(request, host), request.device);
  StereoMatcherSpec spec;
  spec.filter.height = kCalibrationLineImageHeight;
  std::vector<CalibrationSample> samples;
  for (const int count : checked_counts(request)) {
    samples.push_back(host.time_stereo_matcher(spec, count, request.repetitions, request.device));
  }
  calibration.set_samples(stereo_matcher_operation(), std::move(samples));
}

void calibrate_motion_matcher(Calibration& calibration,
                              const CalibrationRequest& request,
                              const CalibrationHost& host) {
  require_timer(host.time_motion_matcher, "motion line matcher");
  require_same_device(calibration, checked_device(request, host), request.device);
  MotionMatcherSpec spec;
  spec.filter.width = kCalibrationLineImageWidth;
  spec.filter.height = kCalibrationLineImageHeight;
  std::vector<CalibrationSample> samples;
  for (const int count : checked_counts(request)) {
    samples.push_back(host.time_motion_matcher(spec, count, request.repetitions, request.device));
  }
  calibration.set_samples(motion_matcher_operation(), std::move(samples));
}

int run_calibrate_command(const std::vector<std::string>& args,
                          std::ostream& out,
                          std::ostream& err,
                          const CalibrationHost& host,
                          const EnvironmentLookup& lookup) {
  CalibrationRequest request;
  std::string path;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string& option = args[i];
    if (option != "--device" && option != "--out" && option != "--repetitions" && option != "--sizes" &&
        option != "--counts") {
      err << "lsfm_gpu_calibrate: unknown option '" << option
          << "'; options are --device N, --out PATH, --repetitions N, --sizes WxH,WxH, --counts N,N\n";
      return 2;
    }
    if (i + 1 >= args.size()) {
      err << "lsfm_gpu_calibrate: " << option << " needs a value\n";
      return 2;
    }
    if (!apply_option(option, args[++i], request, path, err)) return 2;
  }

  if (path.empty()) path = default_calibration_path(lookup);
  if (path.empty()) {
    err << "lsfm_gpu_calibrate: no place to write; pass --out PATH or set LSFM_CALIBRATION\n";
    return 2;
  }

  int code = 0;
  try {
    require_timer(host.time_frequency, "frequency operators");
    Calibration calibration = calibrate_gradient(request, host);
    // One operation at a time, so one that the device cannot run at some size, for example for want of memory, does not
    // discard those already timed.
    const auto add = [&](const std::string& operation, const auto& calibrate) {
      try {
        calibrate();
      } catch (const std::exception& e) {
        err << "lsfm_gpu_calibrate: " << operation << " is not in the calibration: " << e.what() << "\n";
        code = 1;
      }
    };
    for (const FrequencyCalibrationSpec& spec : default_frequency_calibration_specs()) {
      request.frequency_specs = {spec};
      add(frequency_operation(spec), [&] { calibrate_frequency(calibration, request, host); });
    }
    if (host.time_edges) {
      for (const EdgeCalibrationSpec spec : default_edge_calibration_specs()) {
        request.edge_specs = {spec};
        add(edge_operation(spec), [&] { calibrate_edges(calibration, request, host); });
      }
    }
    if (host.time_matching) {
      add(matcher_operation(kCalibrationDescriptorSize), [&] {
        const Calibration matching = calibrate_matching(request, host);
        for (const auto& [operation, entry] : matching.entries()) calibration.set_samples(operation, entry.samples);
      });
    }
    if (host.time_lbd) {
      add(lbd_operation(LbdSpec()), [&] { calibrate_lbd(calibration, request, host); });
    }
    if (host.time_lr) {
      add(lr_operation(), [&] { calibrate_lr(calibration, request, host); });
    }
    if (host.time_lsd_chains) {
      add(lsd_chains_operation(), [&] { calibrate_lsd_chains(calibration, request, host); });
    }
    if (host.time_stereo_filter) {
      add(stereo_filter_operation(), [&] { calibrate_stereo_filter(calibration, request, host); });
    }
    if (host.time_motion_filter) {
      add(motion_filter_operation(), [&] { calibrate_motion_filter(calibration, request, host); });
    }
    if (host.time_stereo_matcher) {
      add(stereo_matcher_operation(), [&] { calibrate_stereo_matcher(calibration, request, host); });
    }
    if (host.time_motion_matcher) {
      add(motion_matcher_operation(), [&] { calibrate_motion_matcher(calibration, request, host); });
    }
    calibration.save(path);
    report(calibration, out);
    out << "written to " << path << "\n";
  } catch (const std::exception& e) {
    err << "lsfm_gpu_calibrate: " << e.what() << "\n";
    return 1;
  }
  return code;
}

}  // namespace lsfm
