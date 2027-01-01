//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_line_stream.cpp
/// @brief Tests of the line detection in the background: the order, the bound and the errors on the CPU, and the device
/// against `LsdChains`

#include <gpu/detail/chain_stream.hpp>
#include <gpu/detail/device_line_chains.hpp>
#include <gpu/environment.hpp>
#include <gpu/lbd.hpp>
#include <gpu/line_stream.hpp>
#include <gpu/lsd_chains.hpp>
#include <imgproc/derivative.hpp>
#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <new>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

using lsfm::Backend;
using lsfm::BackendContext;
using lsfm::BackendMode;
using lsfm::BackendPolicy;
using lsfm::LbdSpec;
using lsfm::LineStream;
using lsfm::LineStreamSettings;
using lsfm::LsdChains;
using lsfm::StreamedLines;
using lsfm::SwitchedLbd;
using lsfm::detail::ChainFinders;
using lsfm::detail::ChainGradient;
using lsfm::detail::ChainSettings;
using lsfm::detail::ChainStream;
using lsfm::detail::DescribedChains;

using Segments = std::vector<lsfm::LineSegment2f>;

BackendPolicy policy_of(BackendMode mode) {
  BackendPolicy policy;
  policy.mode = mode;
  return policy;
}

BackendContext context_of(bool cuda_usable) {
  BackendContext context;
  context.cuda_usable = cuda_usable;
  return context;
}

/// @brief A stream or a detector on the CPU.
const BackendPolicy kCpuPolicy = policy_of(BackendMode::kCpu);

/// @brief A frame under noise whose quadrangle moves with the index, so that no two frames have the same segments.
cv::Mat frame_of(int index, const cv::Size& size = cv::Size(320, 240)) {
  cv::Mat image(size, CV_8UC1, cv::Scalar(60));
  const int shift = 3 * index % (size.width / 3);
  const std::vector<cv::Point> quad{{10 + shift, 20},
                                    {size.width / 2 + shift, 10 + index % 7},
                                    {size.width / 2 + shift, size.height - 20},
                                    {25 + shift, size.height - 35}};
  cv::fillConvexPoly(image, quad, cv::Scalar(200));
  cv::Mat noise(size, CV_8UC1);
  cv::RNG rng(static_cast<std::uint64_t>(index) + 1);
  rng.fill(noise, cv::RNG::UNIFORM, 0, 50);
  cv::GaussianBlur(image + noise, image, cv::Size(5, 5), 1.0);
  return image;
}

/// @brief What the detector finds, with the settings of a stream.
Segments reference(const cv::Mat& image,
                   const LineStreamSettings& settings = {},
                   BackendMode mode = BackendMode::kCpu) {
  LsdChains<float> detector(policy_of(mode), context_of(mode != BackendMode::kCpu));
  detector.thresholdLow(settings.nms_th_low);
  detector.thresholdHigh(settings.nms_th_high);
  detector.minPixels(settings.edge_min_pixels);
  detector.maxGap(settings.edge_max_gap);
  detector.distance(settings.split_error_distance);
  detector.flags(settings.line_flags);
  detector.kernelSize(settings.grad_kernel_size);
  detector.detect(image);
  const auto& segments = detector.lineSegments();
  return Segments(segments.begin(), segments.end());
}

/// @brief Both come from the same code on the same backend, so they are equal to the last bit.
void expect_equal(const Segments& actual, const Segments& expected) {
  ASSERT_EQ(actual.size(), expected.size());
  for (std::size_t i = 0; i != expected.size(); ++i) {
    EXPECT_EQ(actual[i].normalX(), expected[i].normalX()) << i;
    EXPECT_EQ(actual[i].normalY(), expected[i].normalY()) << i;
    EXPECT_EQ(actual[i].endPoints(), expected[i].endPoints()) << i;
  }
}

/// @brief The oldest pending frame of a stream, which has to have one.
template <class Stream>
auto next(Stream& stream) {
  auto found = stream.pop();
  if (!found) throw std::logic_error("no frame is pending");
  return std::move(*found);
}

LineStream<float> cpu_stream(int depth = 2) {
  LineStreamSettings settings;
  settings.depth = depth;
  return LineStream<float>(settings, kCpuPolicy, context_of(false));
}

TEST(Stream, FramesComeBackInOrder) {
  LineStream<float> stream = cpu_stream(3);
  EXPECT_FALSE(stream.pop().has_value());
  EXPECT_FALSE(stream.ready());
  int popped = 0;
  const auto pop = [&] {
    const auto lines = next(stream);
    EXPECT_EQ(lines.frame, static_cast<std::uint64_t>(popped));
    EXPECT_EQ(lines.choice.backend, Backend::kCpu);
    EXPECT_FALSE(lines.choice.reason.empty());
    EXPECT_GT(lines.milliseconds, 0.0);
    const Segments expected = reference(frame_of(popped));
    EXPECT_GT(expected.size(), 3U);
    expect_equal(lines.segments, expected);
    ++popped;
  };
  for (int index = 0; index != 10; ++index) {
    ASSERT_TRUE(stream.push(frame_of(index)));
    if (stream.pending() == 3) pop();
  }
  while (stream.pending() > 0) pop();
  EXPECT_EQ(popped, 10);
  EXPECT_FALSE(stream.pop().has_value());
}

TEST(Stream, AFullStreamTakesNothing) {
  for (const int depth : {1, 2, 4}) {
    SCOPED_TRACE(depth);
    LineStream<float> stream = cpu_stream(depth);
    for (int index = 0; index != depth; ++index) ASSERT_TRUE(stream.push(frame_of(index)));
    EXPECT_FALSE(stream.push(frame_of(90)));
    EXPECT_EQ(stream.pending(), depth);
    ASSERT_TRUE(stream.pop().has_value());
    EXPECT_EQ(stream.pending(), depth - 1);
    ASSERT_TRUE(stream.push(frame_of(depth)));
    // The refused frame got no number and left nothing behind.
    std::uint64_t number = 1;
    while (const auto lines = stream.pop()) {
      EXPECT_EQ(lines->frame, number);
      expect_equal(lines->segments, reference(frame_of(static_cast<int>(number))));
      ++number;
    }
    EXPECT_EQ(number, static_cast<std::uint64_t>(depth) + 1);
  }
}

TEST(Stream, TheCallerMayReuseItsImage) {
  LineStream<float> stream = cpu_stream();
  cv::Mat image = frame_of(4);
  ASSERT_TRUE(stream.push(image));
  image.setTo(0);
  expect_equal(next(stream).segments, reference(frame_of(4)));
}

TEST(Stream, OneThreadPushesAndAnotherPops) {
  constexpr int kFrames = 40;
  LineStream<float> stream = cpu_stream();
  // Joined on leaving, also where an expectation throws.
  const std::jthread camera([&stream] {
    for (int index = 0; index != kFrames;) {
      if (stream.push(frame_of(index))) {
        ++index;
      } else {
        std::this_thread::yield();
      }
    }
  });
  std::vector<StreamedLines<float>> results;
  while (results.size() != kFrames) {
    if (auto lines = stream.pop()) {
      results.push_back(std::move(*lines));
    } else {
      std::this_thread::yield();
    }
  }
  for (int index = 0; index != kFrames; ++index) {
    SCOPED_TRACE(index);
    const auto& lines = results[static_cast<std::size_t>(index)];
    EXPECT_EQ(lines.frame, static_cast<std::uint64_t>(index));
    expect_equal(lines.segments, reference(frame_of(index)));
  }
}

TEST(Stream, ReadySaysThatAFrameIsDone) {
  LineStream<float> stream = cpu_stream();
  ASSERT_TRUE(stream.push(frame_of(0)));
  while (!stream.ready()) std::this_thread::yield();
  EXPECT_EQ(stream.pending(), 1);
  EXPECT_TRUE(stream.pop().has_value());
  EXPECT_FALSE(stream.ready());
}

/// @brief Holds the detection of every frame up until it is told to go on.
class Gate {
 public:
  ChainFinders finders() {
    ChainFinders finders;
    finders.on_cpu = [this](const cv::Mat& image, const ChainSettings& settings, ChainGradient* gradient) {
      std::unique_lock lock(mutex_);
      ++entered_;
      changed_.notify_all();
      changed_.wait(lock, [this] { return open_; });
      return lsfm::detail::detect_line_chains(image, settings, gradient);
    };
    return finders;
  }

  /// @brief Wait until a frame is held up.
  void wait_for_a_frame() {
    std::unique_lock lock(mutex_);
    changed_.wait(lock, [this] { return entered_ != 0; });
  }

  void open() {
    const std::lock_guard lock(mutex_);
    open_ = true;
    changed_.notify_all();
  }

  int entered() {
    const std::lock_guard lock(mutex_);
    return entered_;
  }

 private:
  std::mutex mutex_{};
  std::condition_variable changed_{};
  int entered_ = 0;
  bool open_ = false;
};

TEST(Stream, PushDoesNotWaitForTheDetection) {
  Gate gate;
  ChainStream stream(ChainSettings{}, 3, std::nullopt, kCpuPolicy, context_of(false), gate.finders());
  // Were a frame detected in `push`, the first call would never return.
  for (int index = 0; index != 3; ++index) ASSERT_TRUE(stream.push(frame_of(index)));
  EXPECT_FALSE(stream.ready());
  EXPECT_EQ(stream.pending(), 3);
  gate.open();
  for (std::uint64_t number = 0; number != 3; ++number) EXPECT_EQ(next(stream).number, number);
}

TEST(Stream, EndsAfterTheFrameInWorkAndDropsTheOthers) {
  Gate gate;
  {
    std::optional<ChainStream> stream;
    stream.emplace(ChainSettings{}, 4, std::nullopt, kCpuPolicy, context_of(false), gate.finders());
    for (int index = 0; index != 4; ++index) ASSERT_TRUE(stream->push(frame_of(index)));
    gate.wait_for_a_frame();
    // The gate opens a while after the stream was told to end; until then the stream waits for its frame.
    const std::jthread opener([&gate] {
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
      gate.open();
    });
    stream.reset();
  }
  EXPECT_EQ(gate.entered(), 1);
}

TEST(Stream, AnErrorBelongsToItsFrame) {
  ChainFinders finders;
  int calls = 0;
  finders.on_cpu = [&calls](const cv::Mat& image, const ChainSettings& settings, ChainGradient* gradient) {
    if (calls++ == 1) throw std::bad_alloc();
    return lsfm::detail::detect_line_chains(image, settings, gradient);
  };
  ChainStream stream(ChainSettings{}, 2, std::nullopt, kCpuPolicy, context_of(false), finders);
  for (std::uint64_t number = 0; number != 5; ++number) {
    ASSERT_TRUE(stream.push(frame_of(static_cast<int>(number))));
    if (number == 1) {
      EXPECT_THROW(static_cast<void>(stream.pop()), std::bad_alloc);
      EXPECT_EQ(stream.pending(), 0);
      continue;
    }
    const auto found = next(stream);
    EXPECT_EQ(found.number, number);
    expect_equal(lsfm::detail::to_line_segments<float>(found.chains), reference(frame_of(static_cast<int>(number))));
  }
}

TEST(Stream, SeveralThreadsMayPop) {
  constexpr std::size_t kFrames = 60;
  LineStream<float> stream = cpu_stream(4);
  std::mutex mutex;
  std::vector<std::uint64_t> numbers;
  {
    std::vector<std::jthread> threads;  // joined on leaving
    for (int i = 0; i != 3; ++i) {
      threads.emplace_back([&] {
        for (;;) {
          const auto lines = stream.pop();
          const std::lock_guard lock(mutex);
          if (lines) numbers.push_back(lines->frame);
          if (numbers.size() == kFrames) return;
        }
      });
    }
    for (std::size_t taken = 0; taken != kFrames;) {
      if (stream.push(frame_of(static_cast<int>(taken), cv::Size(64, 64)))) ++taken;
    }
  }
  std::sort(numbers.begin(), numbers.end());
  ASSERT_EQ(numbers.size(), kFrames);
  for (std::size_t i = 0; i != kFrames; ++i) EXPECT_EQ(numbers[i], i);
}

TEST(Stream, TheFrameSizeMayChange) {
  LineStream<float> stream = cpu_stream();
  const std::vector<cv::Size> sizes{{320, 240}, {200, 300}, {64, 64}, {640, 480}, {320, 240}};
  const auto pop = [&] {
    const auto lines = next(stream);
    const auto i = static_cast<std::size_t>(lines.frame);
    expect_equal(lines.segments, reference(frame_of(static_cast<int>(i), sizes[i])));
  };
  for (std::size_t i = 0; i != sizes.size(); ++i) {
    ASSERT_TRUE(stream.push(frame_of(static_cast<int>(i), sizes[i])));
    if (stream.pending() == 2) pop();
  }
  pop();
}

TEST(Stream, ARegionIsAnImageOfItsOwn) {
  LineStream<float> stream = cpu_stream();
  const cv::Mat region = frame_of(2)(cv::Rect(40, 30, 200, 160));
  ASSERT_TRUE(stream.push(region));
  expect_equal(next(stream).segments, reference(region.clone()));

  // It may go to the device, which fails here, while `LsdChains` keeps a region on the CPU.
  BackendPolicy policy = policy_of(BackendMode::kCuda);
  policy.device = 1000;
  LineStream<float> other(LineStreamSettings{}, policy, context_of(true));
  ASSERT_TRUE(other.push(region));
  const std::string reason = next(other).choice.reason;
  EXPECT_EQ(reason.rfind("the device failed (", 0), 0U) << reason;
}

TEST(Stream, GivesDoubleSegmentsToo) {
  LineStream<double> stream(LineStreamSettings{}, kCpuPolicy, context_of(false));
  ASSERT_TRUE(stream.push(frame_of(3)));
  const auto lines = next(stream);
  const Segments expected = reference(frame_of(3));
  ASSERT_EQ(lines.segments.size(), expected.size());
  EXPECT_NEAR(lines.segments[0].normalX(), static_cast<double>(expected[0].normalX()), 1e-6);
}

TEST(Settings, AreThoseOfLsdChains) {
  const LsdChains<float> detector(kCpuPolicy, context_of(false));
  const LineStreamSettings defaults;
  EXPECT_EQ(defaults.nms_th_low, detector.thresholdLow());
  EXPECT_EQ(defaults.nms_th_high, detector.thresholdHigh());
  EXPECT_EQ(defaults.edge_min_pixels, detector.minPixels());
  EXPECT_EQ(defaults.edge_max_gap, detector.maxGap());
  EXPECT_EQ(defaults.split_error_distance, detector.distance());
  EXPECT_EQ(defaults.line_flags, detector.flags());
  EXPECT_EQ(defaults.grad_kernel_size, detector.kernelSize());

  LineStreamSettings settings;
  settings.nms_th_low = 0.03F;
  settings.nms_th_high = 0.05F;
  settings.edge_min_pixels = 20;
  settings.split_error_distance = 1.F;
  settings.grad_kernel_size = 5;
  LineStream<float> stream(settings, kCpuPolicy, context_of(false));
  ASSERT_TRUE(stream.push(frame_of(5)));
  const Segments expected = reference(frame_of(5), settings);
  EXPECT_NE(expected.size(), reference(frame_of(5)).size());
  expect_equal(next(stream).segments, expected);

  // The gaps are too short to matter beside those settings.
  LineStreamSettings joined;
  joined.edge_max_gap = 4;
  LineStreamSettings cut = joined;
  cut.line_flags = lsfm::CC_CORNER_RULE;
  EXPECT_NE(reference(frame_of(5), joined).size(), reference(frame_of(5)).size());
  EXPECT_NE(reference(frame_of(5), cut).size(), reference(frame_of(5), joined).size());
  LineStream<float> other(cut, kCpuPolicy, context_of(false));
  ASSERT_TRUE(other.push(frame_of(5)));
  expect_equal(next(other).segments, reference(frame_of(5), cut));
}

TEST(Settings, OutOfRangeAreRefused) {
  const auto refused = [](auto change) {
    LineStreamSettings settings;
    change(settings);
    EXPECT_THROW(LineStream<float>(settings, kCpuPolicy, context_of(false)), std::invalid_argument);
  };
  refused([](LineStreamSettings& s) { s.nms_th_low = 0.F; });
  refused([](LineStreamSettings& s) { s.nms_th_high = 1.5F; });
  refused([](LineStreamSettings& s) { s.nms_th_low = 0.5F; });
  refused([](LineStreamSettings& s) { s.edge_min_pixels = 1; });
  refused([](LineStreamSettings& s) { s.split_error_distance = -1.F; });
  refused([](LineStreamSettings& s) { s.grad_kernel_size = 9; });
  refused([](LineStreamSettings& s) { s.edge_max_gap = -1; });
  refused([](LineStreamSettings& s) { s.line_flags = lsfm::CC_FIND_NEAR_COMPLEX; });
  refused([](LineStreamSettings& s) { s.depth = 0; });
  refused([](LineStreamSettings& s) { s.descriptors = LbdSpec{0, 7}; });
  refused([](LineStreamSettings& s) { s.descriptors = LbdSpec{9, 101}; });
}

/// @brief The descriptors of segments from the Sobel derivatives of their image, computed apart from the stream.
cv::Mat reference_descriptors(const cv::Mat& image,
                              const Segments& segments,
                              const LbdSpec& spec = {},
                              int taps = LineStreamSettings().grad_kernel_size) {
  cv::Mat dx;
  cv::Mat dy;
  lsfm::SobelDerivative<uchar, short>(taps).process(image, dx, dy);
  SwitchedLbd lbd(spec, kCpuPolicy, context_of(false));
  return lbd.describe(dx, dy, segments);
}

/// @brief Both are to be equal to the last bit. With fast-math, as `--config=release` builds, the CPU rounds
/// differently than the device, and a sample right between two pixels can be read from either: at most one value in
/// twenty may differ by more than the last digits, and by no more than 0.15.
void expect_equal_rows(const cv::Mat& actual, const cv::Mat& expected) {
  ASSERT_EQ(actual.type(), CV_32FC1);
  ASSERT_EQ(actual.size(), expected.size());
  int different = 0;
  for (int row = 0; row != expected.rows; ++row) {
    for (int col = 0; col != expected.cols; ++col) {
      const float a = actual.at<float>(row, col);
      const float b = expected.at<float>(row, col);
#if defined(LSFM_FAST_MATH)
      EXPECT_NEAR(a, b, 0.15F) << "line " << row << ", value " << col;
      if (std::abs(a - b) > 1e-5F) ++different;
#else
      if (!(a == b)) ++different;
#endif
    }
  }
#if defined(LSFM_FAST_MATH)
  EXPECT_LE(different, static_cast<int>(expected.total() / 20)) << "of " << expected.total() << " values";
#else
  EXPECT_EQ(different, 0) << "of " << expected.total() << " values";
#endif
}

/// @brief Two gray frames, which have no segment, and small ones of several sizes.
std::vector<cv::Mat> frames_to_describe() {
  std::vector<cv::Mat> frames{cv::Mat(120, 160, CV_8UC1, cv::Scalar(90)), cv::Mat(2, 50, CV_8UC1, cv::Scalar(90))};
  int index = 0;
  for (const cv::Size& size : {cv::Size(320, 240), cv::Size(640, 480), cv::Size(97, 211)}) {
    frames.push_back(frame_of(index++, size));
  }
  // Dense edges, so that hundreds of short segments of every direction reach beyond the image.
  cv::Mat noise(200, 300, CV_8UC1);
  cv::RNG rng(11);
  rng.fill(noise, cv::RNG::UNIFORM, 0, 256);
  cv::GaussianBlur(noise, noise, cv::Size(9, 9), 2.0);
  frames.push_back(noise);
  return frames;
}

/// @brief Every frame of a stream with descriptors has the segments of one without and the reference's descriptors.
void expect_described(BackendMode mode, Backend backend) {
  const std::vector<cv::Mat> frames = frames_to_describe();
  for (const int taps : {3, 5, 7}) {
    for (const LbdSpec spec : {LbdSpec{}, LbdSpec{4, 3}, LbdSpec{1, 12}}) {
      SCOPED_TRACE(std::to_string(taps) + " taps, " + lsfm::lbd_operation(spec));
      LineStreamSettings settings;
      settings.grad_kernel_size = taps;
      settings.descriptors = spec;
      LineStream<float> stream(settings, policy_of(mode), context_of(mode != BackendMode::kCpu));
      for (std::size_t i = 0; i != frames.size(); ++i) {
        SCOPED_TRACE(i);
        ASSERT_TRUE(stream.push(frames[i]));
        const auto lines = next(stream);
        // The device cannot mirror the border of an image that is no larger than half the kernel.
        const bool small = frames[i].rows <= taps / 2;
        EXPECT_EQ(lines.choice.backend, small ? Backend::kCpu : backend) << lines.choice.reason;
        EXPECT_EQ(lines.descriptor_choice.backend, small ? Backend::kCpu : backend) << lines.descriptor_choice.reason;
        EXPECT_FALSE(lines.descriptor_choice.reason.empty());
        expect_equal(lines.segments, reference(frames[i], settings, mode));
        EXPECT_EQ(lines.segments.empty(), i < 2);
        ASSERT_EQ(lines.descriptors.cols, 8 * spec.bands);
        expect_equal_rows(lines.descriptors, reference_descriptors(frames[i], lines.segments, spec, taps));
      }
    }
  }
}

TEST(Descriptors, AreThoseOfTheSegmentsAndTheSobelDerivatives) { expect_described(BackendMode::kCpu, Backend::kCpu); }

TEST(Descriptors, AreNotComputedUnlessAskedFor) {
  LineStream<float> stream = cpu_stream();
  ASSERT_TRUE(stream.push(frame_of(0)));
  const auto lines = next(stream);
  EXPECT_FALSE(lines.segments.empty());
  EXPECT_EQ(lines.descriptors.cols, 0);
  EXPECT_TRUE(lines.descriptors.empty());
  EXPECT_TRUE(lines.descriptor_choice.reason.empty());
}

TEST(Descriptors, BelongToTheirFrameAndStayWithTheCaller) {
  LineStreamSettings settings;
  settings.depth = 3;
  settings.descriptors = LbdSpec{};
  LineStream<double> stream(settings, kCpuPolicy, context_of(false));
  std::vector<StreamedLines<double>> results;
  for (int index = 0; index != 8; ++index) {
    if (stream.pending() == 3) results.push_back(next(stream));
    ASSERT_TRUE(stream.push(frame_of(index)));
  }
  while (stream.pending() > 0) results.push_back(next(stream));
  for (int index = 0; index != 8; ++index) {
    SCOPED_TRACE(index);
    const Segments segments = reference(frame_of(index));
    expect_equal_rows(results[static_cast<std::size_t>(index)].descriptors,
                      reference_descriptors(frame_of(index), segments));
  }
}

TEST(Descriptors, AreComputedWhereTheDeviceFails) {
  BackendPolicy policy = policy_of(BackendMode::kCuda);
  policy.device = 1000;
  LineStreamSettings settings;
  settings.descriptors = LbdSpec{};
  LineStream<float> stream(settings, policy, context_of(true));
  ASSERT_TRUE(stream.push(frame_of(1)));
  const auto lines = next(stream);
  EXPECT_EQ(lines.choice.backend, Backend::kCpu);
  EXPECT_EQ(lines.descriptor_choice.backend, Backend::kCpu);
  EXPECT_EQ(lines.choice.reason.rfind("the device failed (", 0), 0U) << lines.choice.reason;
  expect_equal(lines.segments, reference(frame_of(1)));
  expect_equal_rows(lines.descriptors, reference_descriptors(frame_of(1), lines.segments));
}

TEST(Descriptors, ASmallFrameAsksThePolicyForThemAlone) {
  // The frame has too few pixels for the device, and its descriptors sample enough of them.
  BackendPolicy policy;
  policy.device = 1000;  // Where the policy chooses CUDA, the device is tried and fails.
  policy.min_pixels = std::uint64_t{320} * 240 + 1;
  LineStreamSettings settings;
  settings.descriptors = LbdSpec{9, 60};
  LineStream<float> stream(settings, policy, context_of(true));
  ASSERT_TRUE(stream.push(frame_of(0)));
  const auto lines = next(stream);
  EXPECT_NE(lines.choice.reason.rfind("the device failed (", 0), 0U) << lines.choice.reason;
  const std::string& reason = lines.descriptor_choice.reason;
  EXPECT_TRUE(reason.rfind("the device failed (", 0) == 0 || reason == "this build has no CUDA LBD descriptor")
      << reason;
}

TEST(Stream, ARefusedImageIsNotTaken) {
  LineStream<float> stream = cpu_stream();
  ASSERT_TRUE(stream.push(frame_of(0)));
  cv::Mat color;
  cv::cvtColor(frame_of(0), color, cv::COLOR_GRAY2BGR);
  EXPECT_THROW(static_cast<void>(stream.push(color)), std::invalid_argument);
  EXPECT_THROW(static_cast<void>(stream.push(cv::Mat())), std::invalid_argument);
  EXPECT_THROW(static_cast<void>(stream.push(cv::Mat::zeros(1, 32768, CV_8UC1))), std::invalid_argument);
  EXPECT_EQ(stream.pending(), 1);
  ASSERT_TRUE(stream.push(frame_of(1)));
  EXPECT_EQ(next(stream).frame, 0U);
  const auto second = next(stream);
  EXPECT_EQ(second.frame, 1U);
  expect_equal(second.segments, reference(frame_of(1)));
}

TEST(Backends, ADeviceErrorRunsOnTheCpuAndSaysSo) {
  BackendPolicy policy = policy_of(BackendMode::kCuda);
  policy.device = 1000;  // No machine has this many devices, and a build without CUDA has none, so using it fails.
  LineStream<float> stream(LineStreamSettings{}, policy, context_of(true));
  for (int index = 0; index != 5; ++index) {
    ASSERT_TRUE(stream.push(frame_of(index)));
    const auto lines = next(stream);
    EXPECT_EQ(lines.choice.backend, Backend::kCpu);
    EXPECT_EQ(lines.choice.reason.rfind("the device failed (", 0), 0U) << lines.choice.reason;
    expect_equal(lines.segments, reference(frame_of(index)));
  }
}

TEST(Backends, TheThresholdCountsThePixelsOfEachFrame) {
  BackendPolicy policy;
  policy.device = 1000;  // Where the policy chooses CUDA, the device is tried and fails.
  policy.min_pixels = std::uint64_t{320} * 240;
  LineStream<float> stream(LineStreamSettings{}, policy, context_of(true));
  for (const bool enough : {true, false}) {
    ASSERT_TRUE(stream.push(frame_of(0, enough ? cv::Size(320, 240) : cv::Size(319, 240))));
    const std::string reason = next(stream).choice.reason;
    EXPECT_EQ(reason.rfind("the device failed (", 0) == 0, enough) << reason;
  }
}

/// @brief Whether device 0 can run the kernels; without it the running test is skipped or, where a device is required,
/// failed.
bool have_device() {
  if (lsfm::cuda_available(0)) return true;
  if (!lsfm::process_environment()("LSFM_REQUIRE_CUDA_DEVICE").value_or("").empty()) {
    ADD_FAILURE() << "no usable CUDA device, and LSFM_REQUIRE_CUDA_DEVICE is set";
  } else {
    [] { GTEST_SKIP() << "no usable CUDA device"; }();
  }
  return false;
}

TEST(DevicePath, AFullStreamGivesWhatTheDetectorGives) {
  if (!have_device()) return;
  // A size change in the middle makes the buffers anew while other frames are in work.
  constexpr int kFrames = 60;
  const auto size_of = [](int index) { return index / 20 == 1 ? cv::Size(640, 480) : cv::Size(1920, 1080); };
  for (const int depth : {1, 3}) {
    SCOPED_TRACE(depth);
    LineStreamSettings settings;
    settings.depth = depth;
    LineStream<float> stream(settings, policy_of(BackendMode::kCuda), context_of(true));
    int pushed = 0;
    for (int popped = 0; popped != kFrames; ++popped) {
      SCOPED_TRACE(popped);
      while (pushed != kFrames && stream.push(frame_of(pushed, size_of(pushed)))) ++pushed;
      const auto lines = next(stream);
      ASSERT_EQ(lines.choice.backend, Backend::kCuda) << lines.choice.reason;
      EXPECT_EQ(lines.frame, static_cast<std::uint64_t>(popped));
      const Segments expected = reference(frame_of(popped, size_of(popped)), settings, BackendMode::kCuda);
      EXPECT_FALSE(expected.empty());
      expect_equal(lines.segments, expected);
    }
  }
}

TEST(DevicePath, AFailureInTheWorkerCostsOnlyItsFrameTheDevice) {
  if (!have_device()) return;
  lsfm::detail::DeviceLineChains detector(0);
  int calls = 0;
  ChainFinders finders;
  // The detection of every second frame succeeds, and its description fails.
  finders.on_device = [&](lsfm::detail::DeviceFrame& frame, const ChainSettings& settings,
                          const lsfm::detail::LbdBands<float>* bands) {
    DescribedChains found{detector.detect(frame, settings), cv::Mat()};
    if (calls++ % 2 == 1) throw std::runtime_error("out of order");
    found.descriptors = detector.describe(*bands);
    return found;
  };
  LineStreamSettings settings;
  settings.descriptors = LbdSpec{};
  ChainStream stream(ChainSettings{}, 2, settings.descriptors, policy_of(BackendMode::kCuda), context_of(true),
                     finders);
  for (int index = 0; index != 6; ++index) {
    ASSERT_TRUE(stream.push(frame_of(index)));
    const auto found = next(stream);
    const bool failed = index % 2 == 1;
    EXPECT_EQ(found.choice.backend, failed ? Backend::kCpu : Backend::kCuda);
    EXPECT_EQ(found.choice.reason.find("out of order") != std::string::npos, failed) << found.choice.reason;
    expect_equal(lsfm::detail::to_line_segments<float>(found.chains),
                 reference(frame_of(index), {}, failed ? BackendMode::kCpu : BackendMode::kCuda));
    expect_equal_rows(found.descriptors,
                      reference_descriptors(frame_of(index), lsfm::detail::to_line_segments<float>(found.chains)));
  }
}

TEST(DevicePath, DescribesOnTheDevice) {
  if (!have_device()) return;
  expect_described(BackendMode::kCuda, Backend::kCuda);
}

TEST(DevicePath, DescribesAFullStream) {
  if (!have_device()) return;
  // The next frame is uploaded while the segments of the one before it are described.
  constexpr int kFrames = 12;
  const cv::Size size(1920, 1080);
  LineStreamSettings settings;
  settings.depth = 3;
  settings.descriptors = LbdSpec{};
  LineStream<float> stream(settings, policy_of(BackendMode::kCuda), context_of(true));
  int pushed = 0;
  for (int popped = 0; popped != kFrames; ++popped) {
    SCOPED_TRACE(popped);
    while (pushed != kFrames && stream.push(frame_of(pushed, size))) ++pushed;
    const auto lines = next(stream);
    ASSERT_EQ(lines.descriptor_choice.backend, Backend::kCuda) << lines.choice.reason;
    EXPECT_FALSE(lines.segments.empty());
    expect_equal_rows(lines.descriptors, reference_descriptors(frame_of(popped, size), lines.segments));
  }
}

TEST(DevicePath, EndsWithUploadsUnderWay) {
  if (!have_device()) return;
  for (int round = 0; round != 10; ++round) {
    LineStreamSettings settings;
    settings.depth = 4;
    LineStream<float> stream(settings, policy_of(BackendMode::kCuda), context_of(true));
    for (int index = 0; index != 4; ++index) ASSERT_TRUE(stream.push(frame_of(index, cv::Size(1920, 1080))));
  }
}

}  // namespace
