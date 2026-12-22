//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_edge_source_laplace.cpp
/// @brief Tests of the edge source that finds the zero crossings of a Laplacian

#include <edge/edge_source.hpp>
#include <edge/zc.hpp>
#include <imgproc/derivative_gradient.hpp>
#include <imgproc/laplace.hpp>

#include <gtest/gtest.h>

namespace {

using lsfm::NV;

template <class LAPLACE>
using Edges = lsfm::EdgeSourceLAPLACE<
    LAPLACE,
    lsfm::DerivativeGradient<uchar, short, int, float, lsfm::SobelDerivative, lsfm::QuadraticMagnitude>,
    lsfm::ZeroCrossing<short, short, float>>;

cv::Mat disk_image() {
  cv::Mat img(60, 80, CV_8UC1, cv::Scalar(40));
  cv::circle(img, cv::Point(40, 30), 18, cv::Scalar(200), cv::FILLED);
  cv::GaussianBlur(img, img, cv::Size(5, 5), 1.0);
  return img;
}

TEST(EdgeSourceLaplace, FindsTheCrossingsOfItsFilter) {
  Edges<lsfm::LaplaceSimple<uchar, short>> edges;
  const cv::Mat img = disk_image();
  edges.process(img);
  EXPECT_FALSE(edges.seeds().empty());

  lsfm::ZeroCrossing<short, short, float> crossings;
  crossings.process(edges.laplaceFilter());
  EXPECT_EQ(edges.seeds(), crossings.seeds());
  EXPECT_EQ(cv::norm(edges.directionMap(), crossings.directionMap(), cv::NORM_INF), 0.0);
  EXPECT_EQ(edges.results().count("laplace"), 1U);
}

TEST(EdgeSourceLaplace, HasItsOptionsHoweverItIsConstructed) {
  const cv::Mat img = disk_image();
  Edges<lsfm::LaplaceSimple<uchar, short>> with_options({NV("es_dir_ops", 1)});
  with_options.process(img);

  Edges<lsfm::LaplaceSimple<uchar, short>> without;
  EXPECT_EQ(without.value("es_dir_ops").getInt(), 0);
  without.process(img);
  EXPECT_NE(without.seeds(), with_options.seeds());
  without.value("es_dir_ops", 1);
  without.process(img);
  EXPECT_EQ(without.seeds(), with_options.seeds());
}

TEST(EdgeSourceLaplace, SetsTheOptionsOfItsFilter) {
  Edges<lsfm::LoG<uchar, short>> edges;
  edges.value("grad_kernel_scale", 40.0);
  EXPECT_EQ(edges.laplaceFilter().kernelScale(), 40.0);
  edges.laplaceFilter().kernelSize(7);
  EXPECT_EQ(edges.value("grad_kernel_size").getInt(), 7);
  // Both filters have an option of this name; the Laplacian's is the source's.
  EXPECT_EQ(edges.responseFilter().value("grad_kernel_size").getInt(), 3);
}

}  // namespace
