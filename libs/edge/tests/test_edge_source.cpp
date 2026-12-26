//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_edge_source.cpp
/// @brief Unit tests of the thresholds of the edge sources.

#include <edge/edge_source.hpp>
#include <edge/nms.hpp>
#include <edge/zc.hpp>
#include <imgproc/derivative_gradient.hpp>
#include <imgproc/pc_lgf.hpp>
#include <imgproc/pc_sqf.hpp>
#include <imgproc/quadratureG2.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

using namespace lsfm;

namespace {

using Nms = NonMaximaSuppression<double, double, double>;
using Zc = ZeroCrossing<double, double, double>;

// A strong and a weak square on a plain background.
cv::Mat squares() {
  cv::Mat image(128, 128, CV_8UC1, cv::Scalar(100));
  cv::rectangle(image, cv::Rect(16, 16, 40, 40), cv::Scalar(250), cv::FILLED);
  cv::rectangle(image, cv::Rect(72, 72, 40, 40), cv::Scalar(108), cv::FILLED);
  return image;
}

template <class SOURCE>
size_t edgels(double low, double high) {
  SOURCE source;
  source.value({NV("nms_th_low", low), NV("nms_th_high", high)});
  const cv::Mat image = squares();
  // The second pass shows whether the first one changed the thresholds.
  source.process(image);
  source.process(image);
  EXPECT_DOUBLE_EQ(source.value("nms_th_low").getDouble(), low);
  EXPECT_DOUBLE_EQ(source.value("nms_th_high").getDouble(), high);
  return source.seeds().size();
}

}  // namespace

template <class SOURCE>
class EdgeSourceThresholdTest : public ::testing::Test {};

using Sources =
    ::testing::Types<EdgeSourceGRAD<DerivativeGradient<uchar, short, int, double, SobelDerivative, QuadraticMagnitude>,
                                    NonMaximaSuppression<short, int, double>>,
                     EdgeSourceQUAD<QuadratureG2<uchar, double>, Nms>,
                     EdgeSourceQUADZC<QuadratureG2<uchar, double>, Zc>,
                     EdgeSourcePC<PCLgf<uchar, double>, Nms>,
                     EdgeSourcePC<PCSqf<uchar, double>, Nms>,
                     EdgeSourcePCLZC<PCLSqf<uchar, double>, Zc>>;
TYPED_TEST_SUITE(EdgeSourceThresholdTest, Sources);

TYPED_TEST(EdgeSourceThresholdTest, ThresholdsDecideWhichEdgelsStay) {
  const size_t all = edgels<TypeParam>(0.0, 0.0);
  EXPECT_GT(all, 0u);
  EXPECT_LT(edgels<TypeParam>(0.3, 0.6), all);
  EXPECT_EQ(edgels<TypeParam>(1.5, 2.0), 0u);
}

TEST(EdgeSourceTest, UseDirIsABool) {
  EdgeSourcePC<PCLgf<uchar, double>, Nms> source;
  EXPECT_EQ(source.value("es_use_dir").type(), Value::BOOL);
  source.value("es_use_dir", Value(true));
  EXPECT_TRUE(source.value("es_use_dir").getBool());
  source.value("es_use_dir", Value(0));
  EXPECT_FALSE(source.value("es_use_dir").getBool());
}
