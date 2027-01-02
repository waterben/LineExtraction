//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_device_input.cpp
/// @brief Tests of the stages that take an image already on the device, and a stream.

#include <gpu/detail/chain_switch.hpp>
#include <gpu/device_view.hpp>
#include <gpu/environment.hpp>
#include <gpu/frequency.hpp>
#include <gpu/gradient.hpp>
#include <gpu/line_stream.hpp>
#include <gpu/lsd_chains.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

#if defined(LSFM_WITH_CUDA)
#  include <opencv2/core/cuda.hpp>

#  include <atomic>
#  include <chrono>
#  include <condition_variable>
#  include <mutex>
#  include <thread>
#endif

#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using lsfm::BackendMode;
using lsfm::BackendPolicy;
using lsfm::DeviceImageView;
using lsfm::LsdChains;

BackendPolicy policy_of(BackendMode mode) {
  BackendPolicy policy;
  policy.mode = mode;
  return policy;
}

/// @brief A view of memory on no device, which every stage has to refuse.
DeviceImageView host_view(const cv::Mat& image) {
  return DeviceImageView{image.data, image.step, image.rows, image.cols, image.type(), 0};
}

TEST(DeviceInput, ViewsOfOtherImagesAreRefused) {
  const cv::Mat image(40, 60, CV_8UC1, cv::Scalar(0));
  const cv::Mat color(40, 60, CV_8UC3, cv::Scalar(0, 0, 0));
  LsdChains<float> detector(policy_of(BackendMode::kCpu));
  lsfm::SwitchedGradient gradient(lsfm::GradientSpec(), policy_of(BackendMode::kCpu));
  lsfm::SwitchedQuadratureLgf quadrature(lsfm::QuadratureLgfSpec(), policy_of(BackendMode::kCpu));
  lsfm::SwitchedPhaseCongruency congruency(lsfm::PhaseCongruencySpec(), policy_of(BackendMode::kCpu));
  lsfm::LineStream<float> stream(lsfm::LineStreamSettings(), policy_of(BackendMode::kCpu));

  std::vector<DeviceImageView> refused{host_view(image), host_view(color), DeviceImageView{}};
  DeviceImageView short_rows = host_view(image);
  short_rows.step = 10;
  refused.push_back(short_rows);
  DeviceImageView other_device = host_view(image);
  other_device.device = 1;
  refused.push_back(other_device);
  for (const DeviceImageView& view : refused) {
    EXPECT_THROW(detector.detect(view), std::invalid_argument);
    EXPECT_TRUE(detector.lineSegments().empty());
    EXPECT_THROW(gradient.process(view), std::invalid_argument);
    EXPECT_THROW(quadrature.process(view), std::invalid_argument);
    EXPECT_THROW(congruency.process(view), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(stream.push(view)), std::invalid_argument);
  }
  EXPECT_EQ(stream.pending(), 0);
}

TEST(DeviceInput, ViewTakesTheMembersOfAnImage) {
  struct Image {
    unsigned char* data;
    std::size_t step;
    int rows;
    int cols;
    [[nodiscard]] int type() const { return CV_8UC1; }
  };
  unsigned char pixels[12] = {};
  const DeviceImageView view = DeviceImageView::of(Image{pixels, 4, 3, 4}, 2);
  EXPECT_EQ(view.data, pixels);
  EXPECT_EQ(view.step, 4U);
  EXPECT_EQ(view.rows, 3);
  EXPECT_EQ(view.cols, 4);
  EXPECT_EQ(view.type, CV_8UC1);
  EXPECT_EQ(view.device, 2);
}

#if defined(LSFM_WITH_CUDA)

/// @brief Polygons, lines and noise, so that the detector has many chains to link.
cv::Mat test_image(const cv::Size& size) {
  cv::Mat img(240, 320, CV_8UC1, cv::Scalar(30));
  const std::vector<cv::Point> quad{{30, 50}, {150, 25}, {175, 160}, {55, 180}};
  cv::fillConvexPoly(img, quad, cv::Scalar(220));
  cv::rectangle(img, cv::Rect(200, 120, 90, 60), cv::Scalar(140), cv::FILLED);
  cv::line(img, cv::Point(20, 215), cv::Point(300, 200), cv::Scalar(230), 3, cv::LINE_AA);
  cv::Mat scaled;
  cv::resize(img, scaled, size);
  cv::Mat noise(size, CV_8UC1);
  cv::RNG rng(7);
  rng.fill(noise, cv::RNG::UNIFORM, 0, 20);
  scaled += noise;
  return scaled;
}

/// @brief Skip without a device, or fail where one is demanded.
bool have_device() {
  if (lsfm::cuda_available(0)) return true;
  if (!lsfm::process_environment()("LSFM_REQUIRE_CUDA_DEVICE").value_or("").empty()) {
    ADD_FAILURE() << "no CUDA device, and LSFM_REQUIRE_CUDA_DEVICE is set";
  }
  return false;
}

#  define REQUIRE_DEVICE() \
    if (!have_device()) GTEST_SKIP() << "no CUDA device"

void expect_same(const std::vector<lsfm::LineSegment2f>& actual, const std::vector<lsfm::LineSegment2f>& expected) {
  ASSERT_EQ(actual.size(), expected.size());
  for (std::size_t i = 0; i != expected.size(); ++i) {
    EXPECT_EQ(actual[i].endPoints(), expected[i].endPoints()) << i;
    EXPECT_EQ(actual[i].normalX(), expected[i].normalX()) << i;
    EXPECT_EQ(actual[i].normalY(), expected[i].normalY()) << i;
  }
}

/// @brief A non-blocking stream of its own, which only the work given to it runs on.
cv::cuda::Stream non_blocking_stream() { return cv::cuda::Stream(1); }  // cudaStreamNonBlocking

TEST(DeviceInput, SegmentsOfADeviceImageAreThoseOfTheHostImage) {
  REQUIRE_DEVICE();
  const cv::Mat image = test_image(cv::Size(640, 480));
  LsdChains<float> from_host(policy_of(BackendMode::kCuda));
  from_host.detect(image);
  ASSERT_EQ(from_host.backend(), lsfm::Backend::kCuda) << from_host.choice().reason;
  ASSERT_GT(from_host.lineSegments().size(), 8U);

  cv::cuda::GpuMat device(image);
  LsdChains<float> from_device(policy_of(BackendMode::kAuto));
  from_device.detect(DeviceImageView::of(device));
  EXPECT_EQ(from_device.backend(), lsfm::Backend::kCuda) << from_device.choice().reason;
  expect_same(from_device.lineSegments(), from_host.lineSegments());

  cv::cuda::Stream stream = non_blocking_stream();
  from_device.detect(DeviceImageView::of(device), lsfm::DeviceStream(stream.cudaPtr()));
  EXPECT_EQ(from_device.backend(), lsfm::Backend::kCuda) << from_device.choice().reason;
  expect_same(from_device.lineSegments(), from_host.lineSegments());

  from_device.detect(image, lsfm::DeviceStream(stream.cudaPtr()));
  expect_same(from_device.lineSegments(), from_host.lineSegments());

  LsdChains<float> on_cpu(policy_of(BackendMode::kCpu));
  on_cpu.detect(DeviceImageView::of(device));
  EXPECT_EQ(on_cpu.backend(), lsfm::Backend::kCpu);
  LsdChains<float> reference(policy_of(BackendMode::kCpu));
  reference.detect(image);
  expect_same(on_cpu.lineSegments(), reference.lineSegments());
}

TEST(DeviceInput, ARegionOfADeviceImageIsAnImageOfItsOwn) {
  REQUIRE_DEVICE();
  const cv::Mat image = test_image(cv::Size(640, 480));
  const cv::Rect region(37, 21, 421, 333);
  cv::cuda::GpuMat device(image);
  LsdChains<float> detector(policy_of(BackendMode::kCuda));
  detector.detect(DeviceImageView::of(device(region)));
  const std::vector<lsfm::LineSegment2f> from_region = detector.lineSegments();
  detector.detect(image(region).clone());
  expect_same(from_region, detector.lineSegments());
}

TEST(DeviceInput, TheStreamCopiesADeviceFrameBeforeTheCallerGoesOn) {
  REQUIRE_DEVICE();
  const cv::Mat image = test_image(cv::Size(640, 480));
  lsfm::LineStreamSettings settings;
  settings.descriptors = lsfm::LbdSpec{};
  lsfm::LineStream<float> lines(settings, policy_of(BackendMode::kCuda));
  ASSERT_TRUE(lines.push(image));
  const auto expected = lines.pop();
  ASSERT_TRUE(expected.has_value());

  cv::cuda::Stream producer = non_blocking_stream();
  cv::cuda::GpuMat device;
  device.upload(image, producer);
  ASSERT_TRUE(lines.push(DeviceImageView::of(device), lsfm::DeviceStream(producer.cudaPtr())));
  // The copy is queued on the producer's stream, so this comes after it.
  device.setTo(cv::Scalar(0), producer);
  const auto got = lines.pop();
  ASSERT_TRUE(got.has_value());
  EXPECT_EQ(got->choice.backend, lsfm::Backend::kCuda) << got->choice.reason;
  expect_same(got->segments, expected->segments);
  ASSERT_EQ(got->descriptors.size(), expected->descriptors.size());
  EXPECT_EQ(cv::norm(got->descriptors, expected->descriptors, cv::NORM_INF), 0.0);
  producer.waitForCompletion();

  lsfm::LineStream<float> on_cpu(settings, policy_of(BackendMode::kCpu));
  device.upload(image);
  ASSERT_TRUE(on_cpu.push(DeviceImageView::of(device)));
  const auto from_cpu = on_cpu.pop();
  ASSERT_TRUE(from_cpu.has_value());
  EXPECT_EQ(from_cpu->choice.backend, lsfm::Backend::kCpu);
  ASSERT_TRUE(on_cpu.push(image));
  expect_same(from_cpu->segments, on_cpu.pop()->segments);
}

TEST(DeviceInput, GradientOfADeviceImageIsThatOfTheHostImage) {
  REQUIRE_DEVICE();
  const cv::Mat image = test_image(cv::Size(333, 251));
  lsfm::SwitchedGradient from_host(lsfm::GradientSpec(), policy_of(BackendMode::kCuda));
  from_host.process(image);
  ASSERT_EQ(from_host.backend(), lsfm::Backend::kCuda) << from_host.choice().reason;

  cv::cuda::GpuMat device(image);
  cv::cuda::Stream stream = non_blocking_stream();
  lsfm::SwitchedGradient from_device(lsfm::GradientSpec(), policy_of(BackendMode::kAuto));
  from_device.process(DeviceImageView::of(device), lsfm::DeviceStream(stream.cudaPtr()));
  ASSERT_EQ(from_device.backend(), lsfm::Backend::kCuda) << from_device.choice().reason;
  EXPECT_EQ(cv::norm(from_device.gx(), from_host.gx(), cv::NORM_INF), 0.0);
  EXPECT_EQ(cv::norm(from_device.gy(), from_host.gy(), cv::NORM_INF), 0.0);
  EXPECT_EQ(cv::norm(from_device.magnitude(), from_host.magnitude(), cv::NORM_INF), 0.0);
  EXPECT_EQ(cv::norm(from_device.direction(), from_host.direction(), cv::NORM_INF), 0.0);
}

TEST(DeviceInput, FiltersOfADeviceImageAreThoseOfTheHostImage) {
  REQUIRE_DEVICE();
  const cv::Mat image = test_image(cv::Size(333, 251));
  cv::cuda::GpuMat device(image);
  cv::cuda::Stream stream = non_blocking_stream();
  const lsfm::DeviceStream on(stream.cudaPtr());

  lsfm::SwitchedQuadratureLgf quad_host(lsfm::QuadratureLgfSpec(), policy_of(BackendMode::kCuda));
  lsfm::SwitchedQuadratureLgf quad_device(lsfm::QuadratureLgfSpec(), policy_of(BackendMode::kCuda));
  quad_host.process(image);
  quad_device.process(DeviceImageView::of(device), on);
  ASSERT_EQ(quad_device.backend(), lsfm::Backend::kCuda) << quad_device.choice().reason;
  EXPECT_EQ(cv::norm(quad_device.energy(), quad_host.energy(), cv::NORM_INF), 0.0);
  EXPECT_EQ(cv::norm(quad_device.phase(), quad_host.phase(), cv::NORM_INF), 0.0);

  lsfm::SwitchedPhaseCongruency pc_host(lsfm::PhaseCongruencySpec(), policy_of(BackendMode::kCuda));
  lsfm::SwitchedPhaseCongruency pc_device(lsfm::PhaseCongruencySpec(), policy_of(BackendMode::kCuda));
  pc_host.process(image);
  pc_device.process(DeviceImageView::of(device), on);
  ASSERT_EQ(pc_device.backend(), lsfm::Backend::kCuda) << pc_device.choice().reason;
  EXPECT_EQ(cv::norm(pc_device.phaseCongruency(), pc_host.phaseCongruency(), cv::NORM_INF), 0.0);
  EXPECT_EQ(cv::norm(pc_device.energy(), pc_host.energy(), cv::NORM_INF), 0.0);
}

/// @brief Holds a stream until it is released, or for half a minute.
struct Gate {
  std::mutex mutex{};
  std::condition_variable opened{};
  bool open = false;
  std::atomic<bool> gave_up = false;

  static void wait(int, void* data) {
    Gate& gate = *static_cast<Gate*>(data);
    std::unique_lock lock(gate.mutex);
    if (!gate.opened.wait_for(lock, std::chrono::seconds(30), [&] { return gate.open; })) gate.gave_up = true;
  }

  void release() {
    {
      const std::lock_guard lock(mutex);
      open = true;
    }
    opened.notify_all();
  }
};

/// @brief Hold a stream, queue work for one image on it, hand another image to the same object on a second stream, and
/// let the first stream go a moment later. Without an order between the two, the held work would run last and overwrite
/// the buffers of the second image.
template <class Process>
void process_behind_a_held_stream(const Process& process,
                                  const cv::cuda::GpuMat& first,
                                  const cv::cuda::GpuMat& second,
                                  cv::cuda::Stream& held,
                                  cv::cuda::Stream& other) {
  process(first, held);  // makes the filters and the buffers
  held.waitForCompletion();
  Gate gate;
  held.enqueueHostCallback(&Gate::wait, &gate);
  process(first, held);
  std::thread releaser([&gate] {
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    gate.release();
  });
  process(second, other);
  releaser.join();
  held.waitForCompletion();
  EXPECT_FALSE(gate.gave_up);
}

TEST(DeviceInput, ASecondStreamDoesNotRunIntoTheWorkOfTheFirst) {
  REQUIRE_DEVICE();
  const cv::Mat one = test_image(cv::Size(640, 480));
  cv::Mat two;
  cv::flip(one, two, 1);
  const cv::cuda::GpuMat first(one);
  const cv::cuda::GpuMat second(two);
  // The results are read on the second stream, so both streams have to live as long as the objects are read.
  cv::cuda::Stream held = non_blocking_stream();
  cv::cuda::Stream other = non_blocking_stream();

  lsfm::SwitchedGradient expected_gradient(lsfm::GradientSpec(), policy_of(BackendMode::kCuda));
  expected_gradient.process(two);
  lsfm::SwitchedGradient gradient(lsfm::GradientSpec(), policy_of(BackendMode::kCuda));
  process_behind_a_held_stream(
      [&](const cv::cuda::GpuMat& image, cv::cuda::Stream& on) {
        gradient.process(DeviceImageView::of(image), lsfm::DeviceStream(on.cudaPtr()));
      },
      first, second, held, other);
  EXPECT_EQ(cv::norm(gradient.magnitude(), expected_gradient.magnitude(), cv::NORM_INF), 0.0);

  lsfm::SwitchedQuadratureLgf expected_filter(lsfm::QuadratureLgfSpec(), policy_of(BackendMode::kCuda));
  expected_filter.process(two);
  lsfm::SwitchedQuadratureLgf filter(lsfm::QuadratureLgfSpec(), policy_of(BackendMode::kCuda));
  process_behind_a_held_stream(
      [&](const cv::cuda::GpuMat& image, cv::cuda::Stream& on) {
        filter.process(DeviceImageView::of(image), lsfm::DeviceStream(on.cudaPtr()));
      },
      first, second, held, other);
  EXPECT_EQ(cv::norm(filter.energy(), expected_filter.energy(), cv::NORM_INF), 0.0);
}

TEST(DeviceInput, ADetectionOnItsOwnStreamRunsWhileAnotherStreamIsHeld) {
  REQUIRE_DEVICE();
  const cv::Mat image = test_image(cv::Size(640, 480));
  cv::cuda::GpuMat device(image);
  cv::cuda::Stream mine = non_blocking_stream();
  LsdChains<float> detector(policy_of(BackendMode::kCuda));
  // The first detection makes the filters and the buffers.
  detector.detect(DeviceImageView::of(device), lsfm::DeviceStream(mine.cudaPtr()));
  ASSERT_EQ(detector.backend(), lsfm::Backend::kCuda) << detector.choice().reason;
  const std::vector<lsfm::LineSegment2f> expected = detector.lineSegments();

  // A blocking stream, which any work on the default stream would wait for.
  cv::cuda::Stream held;
  Gate gate;
  held.enqueueHostCallback(&Gate::wait, &gate);
  detector.detect(DeviceImageView::of(device), lsfm::DeviceStream(mine.cudaPtr()));
  const bool held_back = gate.gave_up;
  gate.release();
  held.waitForCompletion();

  EXPECT_FALSE(held_back) << "the detection waited for another stream";
  expect_same(detector.lineSegments(), expected);
}

#endif

}  // namespace
