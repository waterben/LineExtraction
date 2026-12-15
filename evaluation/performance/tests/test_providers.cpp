/// @file test_providers.cpp
/// @brief Holds the benchmark's drone-size synthetic frames and its ETH3D
/// provider to what the benchmark relies on

#include "evaluation/performance/support/providers.hpp"
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <gtest/gtest.h>

#include <filesystem>
#include <set>
#include <string>

namespace {

TEST(Providers, SyntheticFramesHaveSizeAndRepeat) {
  for (const cv::Size size : {cv::Size(1920, 1080), cv::Size(3840, 2160)}) {
    lsfm::perf::SyntheticFrameProvider provider(size);
    lsfm::CVPerformanceData first;
    ASSERT_TRUE(provider.get(first));
    lsfm::CVPerformanceData none;
    EXPECT_FALSE(provider.get(none)) << "one frame per provider";

    provider.rewind();
    lsfm::CVPerformanceData second;
    ASSERT_TRUE(provider.get(second));

    EXPECT_EQ(first.src_gray.size(), size);
    EXPECT_EQ(first.src_gray.type(), CV_8UC1);
    EXPECT_EQ(cv::norm(first.src_gray, second.src_gray, cv::NORM_INF), 0.0);
    double low = 0;
    double high = 0;
    cv::minMaxLoc(first.src_gray, &low, &high);
    EXPECT_LT(low, high) << "the frame is not constant";
  }
}

TEST(Providers, SyntheticFrameIsTheSameInAnotherProvider) {
  lsfm::perf::SyntheticFrameProvider a(cv::Size(1920, 1080));
  lsfm::perf::SyntheticFrameProvider b(cv::Size(1920, 1080));
  lsfm::CVPerformanceData from_a;
  lsfm::CVPerformanceData from_b;
  ASSERT_TRUE(a.get(from_a));
  ASSERT_TRUE(b.get(from_b));
  EXPECT_EQ(cv::norm(from_a.src_gray, from_b.src_gray, cv::NORM_INF), 0.0);
}

TEST(Providers, MissingEth3dIsEmpty) {
  const std::filesystem::path missing = std::filesystem::path(::testing::TempDir()) / "no-eth3d-download-here";
  ASSERT_FALSE(std::filesystem::exists(missing));
  const auto provider = lsfm::perf::makeEth3dProvider(missing);
  ASSERT_NE(provider, nullptr);
  lsfm::CVPerformanceData data;
  EXPECT_FALSE(provider->get(data));
}

TEST(Providers, Eth3dImagesAreNamedByScene) {
  const std::filesystem::path root = std::filesystem::path(::testing::TempDir()) / "eth3d-two-scenes";
  std::filesystem::remove_all(root);
  for (const char* scene : {"courtyard", "delivery_area"}) {
    const std::filesystem::path images = root / scene / "images" / "dslr_images_undistorted";
    std::filesystem::create_directories(images);
    ASSERT_TRUE(cv::imwrite((images / "DSC_0001.png").string(), cv::Mat(8, 8, CV_8UC3, cv::Scalar(9))));
  }

  const auto provider = lsfm::perf::makeEth3dProvider(root);
  std::set<std::string> names;
  lsfm::CVPerformanceData data;
  while (provider->get(data)) names.insert(data.name);
  EXPECT_EQ(names, (std::set<std::string>{"courtyard/DSC_0001.png", "delivery_area/DSC_0001.png"}));

  provider->rewind();
  EXPECT_TRUE(provider->get(data)) << "rewind starts over";
  std::filesystem::remove_all(root);
}

}  // namespace
