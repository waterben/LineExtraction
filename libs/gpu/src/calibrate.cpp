//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include <gpu/calibrate.hpp>

#include <algorithm>
#include <charconv>
#include <chrono>
#include <ostream>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace lsfm {

namespace {

constexpr int kWarmupPasses = 2;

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

/// @brief Check the arguments every calibration shares and read the device.
CheckedRequest check_request(const CalibrationRequest& request, const CalibrationHost& host) {
  if (request.repetitions < 1) throw std::invalid_argument("the number of repetitions must be at least 1");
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

  const std::optional<CudaDevice> device = host.device ? host.device(request.device) : std::nullopt;
  if (!device || !device->compatible) {
    throw std::runtime_error("no usable CUDA device " + std::to_string(request.device) + " to calibrate");
  }
  checked.device = *device;
  return checked;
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

/// @brief Refuse a pass that ran on the CPU as a time of the GPU path. Called in every pass: after a device error the
/// next image tries the device again, so a check at the end would miss a pass that fell back.
template <class Operator>
void require_device_pass(const Operator& op, const std::string& operation, const cv::Size& size) {
  if (op.backend() == Backend::kCuda) return;
  throw std::runtime_error("the GPU path did not run for " + operation + " at " + std::to_string(size.width) + "x" +
                           std::to_string(size.height) + ": " + op.choice().reason);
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
    require_device_pass(gpu, gpu.operation(), size);
  };
  sample.gpu_ms = median_ms(device_pass, repetitions);
  return sample;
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

std::vector<cv::Size> default_calibration_sizes() {
  return {cv::Size(160, 120),  cv::Size(320, 240),   cv::Size(480, 320),   cv::Size(640, 480),  cv::Size(1024, 768),
          cv::Size(1280, 720), cv::Size(1920, 1080), cv::Size(2560, 1440), cv::Size(3840, 2160)};
}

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
      require_device_pass(gpu, gradient_operation(spec), size);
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

void calibrate_frequency(Calibration& calibration, const CalibrationRequest& request, const CalibrationHost& host) {
  require_timer(host.time_frequency, "frequency operators");
  const CheckedRequest checked = check_request(request, host);
  if (!calibration.matches(checked.device)) {
    throw std::invalid_argument("the calibration is of " + calibration.device().name + ", not of CUDA device " +
                                std::to_string(request.device) + ", " + checked.device.name);
  }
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

int run_calibrate_command(const std::vector<std::string>& args,
                          std::ostream& out,
                          std::ostream& err,
                          const CalibrationHost& host,
                          const EnvironmentLookup& lookup) {
  CalibrationRequest request;
  std::string path;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string& option = args[i];
    if (option != "--device" && option != "--out" && option != "--repetitions" && option != "--sizes") {
      err << "lsfm_gpu_calibrate: unknown option '" << option
          << "'; options are --device N, --out PATH, --repetitions N, --sizes WxH,WxH\n";
      return 2;
    }
    if (i + 1 >= args.size()) {
      err << "lsfm_gpu_calibrate: " << option << " needs a value\n";
      return 2;
    }
    const std::string& value = args[++i];
    if (option == "--out") {
      path = value;
    } else if (option == "--sizes") {
      request.sizes.clear();
      std::size_t start = 0;
      while (start <= value.size()) {
        const std::size_t comma = std::min(value.find(',', start), value.size());
        const auto size = parse_size(value.substr(start, comma - start));
        if (!size) {
          err << "lsfm_gpu_calibrate: '" << value << "' is not a list of WxH sizes\n";
          return 2;
        }
        request.sizes.push_back(*size);
        start = comma + 1;
      }
    } else {
      const auto count = parse_count(value);
      if (!count || (option == "--repetitions" && *count < 1)) {
        err << "lsfm_gpu_calibrate: " << option << " needs a " << (option == "--device" ? "non-negative" : "positive")
            << " integer, not '" << value << "'\n";
        return 2;
      }
      (option == "--device" ? request.device : request.repetitions) = *count;
    }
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
    // One operator at a time, so an operator that the device cannot run at some size, for example for want of memory,
    // does not discard the operations already timed.
    for (const FrequencyCalibrationSpec& spec : default_frequency_calibration_specs()) {
      request.frequency_specs = {spec};
      try {
        calibrate_frequency(calibration, request, host);
      } catch (const std::exception& e) {
        err << "lsfm_gpu_calibrate: " << frequency_operation(spec) << " is not in the calibration: " << e.what()
            << "\n";
        code = 1;
      }
    }
    calibration.save(path);
    out << "device: " << calibration.device().name << " (compute " << calibration.device().major << "."
        << calibration.device().minor << ")\n";
    for (const auto& [operation, entry] : calibration.entries()) {
      out << operation << ": ";
      if (entry.min_pixels == kNeverPixels) {
        out << "the GPU never wins at the sizes measured\n";
      } else {
        out << "the GPU wins from " << entry.min_pixels << " pixels\n";
      }
    }
    out << "written to " << path << "\n";
  } catch (const std::exception& e) {
    err << "lsfm_gpu_calibrate: " << e.what() << "\n";
    return 1;
  }
  return code;
}

}  // namespace lsfm
