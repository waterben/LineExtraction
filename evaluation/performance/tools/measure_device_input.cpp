/// @file measure_device_input.cpp
/// @brief Times the line chain detector and the gradient on an image in host memory and on one that is on the device
/// already, and two detectors at once on the default stream and on streams of their own

#include <gpu/device_view.hpp>
#include <gpu/gradient.hpp>
#include <gpu/lsd_chains.hpp>
#include <opencv2/core.hpp>
#include <opencv2/core/cuda.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdlib>
#include <exception>
#include <functional>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

constexpr int kWarmUp = 5;

void print_usage(std::ostream& out) {
  out << "Usage: measure_device_input [--runs N] [--size WxH ...]\n"
         "\n"
         "Times on a CUDA device, as medians in ms over N runs (200 by default):\n"
         "  the detection of LsdChains from host memory, from an image on the device, and from one on the device\n"
         "  with a stream of its own, and one that leaves its results on the device; the gradient and the read of its "
         "magnitude the same way; and the time for N\n"
         "  detections of each of two detectors on two threads, on the default stream and on two streams.\n"
         "The sizes are 1920x1080 and 3840x2160 by default.\n";
}

/// @brief A scene of random strokes under a little noise, as `measure_line_stream` plays it.
cv::Mat synthetic_frame(const cv::Size& size) {
  constexpr int kPixelsPerStroke = 4000;
  cv::Mat scene(size, CV_8UC1, cv::Scalar(128));
  cv::RNG rng(42);
  for (int i = 0; i != size.area() / kPixelsPerStroke + 1; ++i) {
    const cv::Point start(rng.uniform(0, size.width), rng.uniform(0, size.height));
    const cv::Point step(rng.uniform(-120, 121), rng.uniform(-120, 121));
    cv::line(scene, start, start + step, cv::Scalar(rng.uniform(0, 256)), rng.uniform(1, 6), cv::LINE_8);
  }
  cv::Mat noise(size, CV_8UC1);
  rng.fill(noise, cv::RNG::UNIFORM, 0, 9);
  scene += noise;
  return scene;
}

double median_of(int runs, const std::function<void()>& work) {
  for (int i = 0; i != kWarmUp; ++i) work();
  std::vector<double> times;
  for (int i = 0; i != runs; ++i) {
    const Clock::time_point start = Clock::now();
    work();
    times.push_back(std::chrono::duration<double, std::milli>(Clock::now() - start).count());
  }
  std::sort(times.begin(), times.end());
  return times[times.size() / 2];
}

/// @brief The wall time of `runs` calls on each of two threads.
double two_threads(int runs, const std::function<void()>& first, const std::function<void()>& second) {
  for (int i = 0; i != kWarmUp; ++i) {
    first();
    second();
  }
  const auto repeat = [runs](const std::function<void()>& work) {
    for (int i = 0; i != runs; ++i) work();
  };
  const Clock::time_point start = Clock::now();
  std::thread other(repeat, std::cref(second));
  repeat(first);
  other.join();
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

void row(const std::string& name, double milliseconds) {
  std::cout << "  " << std::left << std::setw(46) << name << std::right << std::setw(10) << milliseconds << "\n";
}

void measure(const cv::Size& size, int runs) {
  const cv::Mat image = synthetic_frame(size);
  cv::cuda::GpuMat device(image);
  const lsfm::DeviceImageView view = lsfm::DeviceImageView::of(device);

  lsfm::BackendPolicy policy;
  policy.mode = lsfm::BackendMode::kCuda;

  std::cout << size.width << "x" << size.height << "\n";
  {
    lsfm::LsdChains<float> detector(policy);
    cv::cuda::Stream stream(1);  // cudaStreamNonBlocking
    const lsfm::DeviceStream on(stream.cudaPtr());
    row("detect, image in host memory", median_of(runs, [&] { detector.detect(image); }));
    if (detector.backend() != lsfm::Backend::kCuda) throw std::runtime_error(detector.choice().reason);
    row("detect, image on the device", median_of(runs, [&] { detector.detect(view); }));
    row("detect, image on the device, own stream", median_of(runs, [&] { detector.detect(view, on); }));
    std::cout << "  " << detector.lineSegments().size() << " segments\n";
    lsfm::DeviceLines kept;
    row("detect, results stay on the device", median_of(runs, [&] { kept = detector.detectToDevice(view); }));
    row("the same, then the segments copied to the host", median_of(runs, [&] {
          kept = detector.detectToDevice(view);
          static_cast<void>(kept.lineSegments());
        }));
  }
  {
    lsfm::SwitchedGradient gradient(lsfm::GradientSpec(), policy);
    cv::cuda::Stream stream(1);
    const lsfm::DeviceStream on(stream.cudaPtr());
    row("gradient and magnitude, image in host memory", median_of(runs, [&] {
          gradient.process(image);
          static_cast<void>(gradient.magnitude());
        }));
    row("gradient and magnitude, image on the device", median_of(runs, [&] {
          gradient.process(view);
          static_cast<void>(gradient.magnitude());
        }));
    row("the same on a stream of its own", median_of(runs, [&] {
          gradient.process(view, on);
          static_cast<void>(gradient.magnitude());
        }));
  }
  {
    lsfm::LsdChains<float> first(policy);
    lsfm::LsdChains<float> second(policy);
    cv::cuda::Stream stream_a(1);
    cv::cuda::Stream stream_b(1);
    const lsfm::DeviceStream a(stream_a.cudaPtr());
    const lsfm::DeviceStream b(stream_b.cudaPtr());
    const std::string runs_text = std::to_string(runs);
    row("one detector, " + runs_text + " detections on the device", [&] {
      for (int i = 0; i != kWarmUp; ++i) first.detect(view);
      const Clock::time_point start = Clock::now();
      for (int i = 0; i != runs; ++i) first.detect(view);
      return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    }());
    row("two detectors, " + runs_text + " each, default stream",
        two_threads(runs, [&] { first.detect(view); }, [&] { second.detect(view); }));
    row("two detectors, " + runs_text + " each, own streams",
        two_threads(runs, [&] { first.detect(view, a); }, [&] { second.detect(view, b); }));
  }
}

}  // namespace

int main(int argc, char** argv) {
  try {
    int runs = 200;
    std::vector<cv::Size> sizes;
    for (int i = 1; i < argc; ++i) {
      const std::string name = argv[i];
      if (name == "--help") {
        print_usage(std::cout);
        return EXIT_SUCCESS;
      }
      if (i + 1 == argc) throw std::invalid_argument(name + " needs a value");
      const std::string value = argv[++i];
      if (name == "--runs") {
        runs = std::stoi(value);
        if (runs < 1) throw std::invalid_argument("--runs needs at least 1");
      } else if (name == "--size") {
        const std::size_t cross = value.find('x');
        if (cross == std::string::npos) throw std::invalid_argument("--size needs WxH, got " + value);
        sizes.emplace_back(std::stoi(value.substr(0, cross)), std::stoi(value.substr(cross + 1)));
      } else {
        throw std::invalid_argument("unknown option " + name);
      }
    }
    if (sizes.empty()) sizes = {cv::Size(1920, 1080), cv::Size(3840, 2160)};
    if (!lsfm::cuda_available(0)) throw std::runtime_error("this machine and build have no usable CUDA device");
    std::cout << std::fixed << std::setprecision(2);
    for (const cv::Size& size : sizes) measure(size, runs);
    return EXIT_SUCCESS;
  } catch (const std::exception& e) {
    std::cerr << "measure_device_input: " << e.what() << "\n\n";
    print_usage(std::cerr);
    return EXIT_FAILURE;
  }
}
