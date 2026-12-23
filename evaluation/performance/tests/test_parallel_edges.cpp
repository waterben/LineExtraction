/// @file test_parallel_edges.cpp
/// @brief Holds the multi-threaded edge source of the line detector benchmark to the CPU source it stands beside

#include "evaluation/performance/support/parallel_edges.hpp"
#include "evaluation/performance/support/providers.hpp"
#include <edge/edge_source.hpp>
#include <imgproc/derivative_gradient.hpp>
#include <lsd/lsd_el.hpp>
#include <lsd/lsd_hcv.hpp>
#include <opencv2/core.hpp>

#include <gtest/gtest.h>

namespace {

template <class NMS>
using Edges = lsfm::EdgeSourceGRAD<
    lsfm::DerivativeGradient<uchar, short, int, float, lsfm::SobelDerivative, lsfm::QuadraticMagnitude>,
    lsfm::NonMaximaSuppression<short, int, float, NMS>>;
using Edges8 = Edges<lsfm::FastNMS8<short, int, float>>;
using Edges4 = Edges<lsfm::FastNMS4<short, int, float>>;

/// @brief Sets OpenCV's thread count for one test
class Threads {
 public:
  explicit Threads(int count) { cv::setNumThreads(count); }
  ~Threads() { cv::setNumThreads(-1); }
  Threads(const Threads&) = delete;
  Threads& operator=(const Threads&) = delete;
};

void expectEqual(const cv::Mat& actual, const cv::Mat& expected, const char* what) {
  ASSERT_EQ(actual.size(), expected.size()) << what;
  ASSERT_EQ(actual.type(), expected.type()) << what;
  EXPECT_EQ(cv::norm(actual, expected, cv::NORM_INF), 0.0) << what;
}

template <class CPU>
void expectSameEdges(CPU& cpu, lsfm::perf::ParallelEdgeSource<CPU>& parallel, const cv::Mat& img) {
  SCOPED_TRACE(img.size());
  cpu.process(img);
  parallel.process(img);
  expectEqual(parallel.gx(), cpu.gx(), "gx");
  expectEqual(parallel.gy(), cpu.gy(), "gy");
  expectEqual(parallel.magnitude(), cpu.magnitude(), "magnitude");
  expectEqual(parallel.direction(), cpu.direction(), "direction");
  expectEqual(parallel.directionMap(), cpu.directionMap(), "direction map");
  EXPECT_EQ(parallel.magnitudeMax(), cpu.magnitudeMax());
  EXPECT_EQ(parallel.seeds(), cpu.seeds());
  EXPECT_EQ(parallel.results().size(), cpu.results().size());
}

TEST(ParallelEdges, EveryResultIsTheCpuSources) {
  const Threads threads(5);
  Edges8 cpu8;
  Edges4 cpu4;
  lsfm::perf::ParallelEdgeSource<Edges8> parallel8;
  lsfm::perf::ParallelEdgeSource<Edges4> parallel4;
  // The bands of the smallest are a row or two higher than the border; the sources keep their buffers between sizes.
  for (const cv::Size& size : {cv::Size(641, 479), cv::Size(1920, 1080), cv::Size(40, 11), cv::Size(33, 3)}) {
    const cv::Mat img = lsfm::perf::syntheticFrame(size);
    expectSameEdges(cpu8, parallel8, img);
    expectSameEdges(cpu4, parallel4, img);
    if (size.area() > 100000) {
      EXPECT_GT(cpu8.seeds().size(), 1000U);
      EXPECT_GT(cpu4.seeds().size(), 1000U);
    }
  }
}

TEST(ParallelEdges, OptionsReachEveryBand) {
  const Threads threads(4);
  Edges8 cpu;
  lsfm::perf::ParallelEdgeSource<Edges8> parallel;
  const cv::Mat img = lsfm::perf::syntheticFrame(cv::Size(320, 240));
  expectSameEdges(cpu, parallel, img);
  const std::size_t before = cpu.seeds().size();
  for (lsfm::ValueManager* source :
       {static_cast<lsfm::ValueManager*>(&cpu), static_cast<lsfm::ValueManager*>(&parallel)}) {
    source->value("nms_th_low", 0.03);
    source->value("nms_th_high", 0.09);
    source->value("nms_border", 4);
    source->value("grad_kernel_size", 5);
  }
  expectSameEdges(cpu, parallel, img);
  EXPECT_NE(cpu.seeds().size(), before);
  EXPECT_GT(cpu.seeds().size(), 0U);
}

/// @brief Hold the segments of a detector on the multi-threaded source to those of the same detector on the CPU's.
template <class OnCpu, class OnParallel>
void expectSameSegments(OnCpu& cpu, OnParallel& parallel) {
  const Threads threads(4);
  const cv::Mat img = lsfm::perf::syntheticFrame(cv::Size(640, 480));
  cpu.detect(img);
  parallel.detect(img);
  ASSERT_GT(cpu.lineSegments().size(), 10U);
  ASSERT_EQ(parallel.lineSegments().size(), cpu.lineSegments().size());
  for (std::size_t i = 0; i < cpu.lineSegments().size(); ++i) {
    EXPECT_EQ(parallel.lineSegments()[i].startPoint(), cpu.lineSegments()[i].startPoint()) << i;
    EXPECT_EQ(parallel.lineSegments()[i].endPoint(), cpu.lineSegments()[i].endPoint()) << i;
  }
}

TEST(ParallelEdges, ADetectorOfTheDirectionMapFindsTheSameSegments) {
  lsfm::LsdEL<float, lsfm::Vec2, lsfm::Vec2i, Edges8> cpu;
  lsfm::LsdEL<float, lsfm::Vec2, lsfm::Vec2i, lsfm::perf::ParallelEdgeSource<Edges8>> parallel;
  expectSameSegments(cpu, parallel);
}

TEST(ParallelEdges, ADetectorOfTheLinkedMapFindsTheSameSegments) {
  lsfm::LsdHoughP<float, lsfm::Vec2, Edges8> cpu;
  lsfm::LsdHoughP<float, lsfm::Vec2, lsfm::perf::ParallelEdgeSource<Edges8>> parallel;
  expectSameSegments(cpu, parallel);
}

}  // namespace
