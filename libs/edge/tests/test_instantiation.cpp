//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_instantiation.cpp
/// @brief Compiles every member of the edge templates.
///
/// A template member is only compiled where it is used, so one that nothing calls can be broken without any build
/// failing. Explicit instantiation compiles all of them, and the calls below compile the member templates.

// The strict warnings of the test build would hide the errors: instantiation reports them for members no other
// code compiles.
#pragma GCC diagnostic ignored "-Weffc++"
#pragma GCC diagnostic ignored "-Wconversion"

#include <edge/edge_drawing.hpp>
#include <edge/edge_linking.hpp>
#include <edge/edge_pattern.hpp>
#include <edge/edge_simple.hpp>
#include <edge/fit.hpp>
#include <edge/line_tracer.hpp>
#include <edge/nfa.hpp>
#include <edge/nms.hpp>
#include <edge/segment_sampler.hpp>
#include <edge/spe.hpp>
#include <edge/split.hpp>
#include <edge/threshold.hpp>
#include <edge/zc.hpp>
#include <imgproc/derivative_gradient.hpp>
#include <imgproc/laplace.hpp>

#include <gtest/gtest.h>

#include <vector>

using lsfm::Vec2i;
using Gradient = lsfm::DerivativeGradient<uchar, short, int, float, lsfm::SobelDerivative, lsfm::QuadraticMagnitude>;
using Laplacian = lsfm::LaplaceSimple<uchar, short>;
using Nms = lsfm::NonMaximaSuppression<short, int, float>;
using Zc = lsfm::ZeroCrossing<short, short, float>;
using ExtSplit = lsfm::ExtRamerSplit<lsfm::SimpleMerge<lsfm::ExtSplitCheck<float, short, Vec2i>>>;
using Fit = lsfm::FitLine<lsfm::EigenFit<float, Vec2i>>;

template struct lsfm::PreciseNMS<short, int, false>;
template struct lsfm::FastNMS8<short, int, float>;
template struct lsfm::FastNMS4<short, int, float>;
template class lsfm::NonMaximaSuppression<short, int, float>;
template class lsfm::ZeroCrossing<short, short, float>;
template struct lsfm::PreciseZC<short, short>;
template struct lsfm::FastZC<short, short>;
template class lsfm::RamerSplit<float>;
template class lsfm::ExtRamerSplit<lsfm::SimpleMerge<lsfm::ExtSplitCheck<float, short, Vec2i>>>;
template class lsfm::LeastSquareSplit<float>;
template class lsfm::AdaptiveLeastSquareSplit<float>;
template class lsfm::RegressionFit<float, Vec2i>;
template class lsfm::EigenFit<float, Vec2i>;
template class lsfm::EigenCVFit<float, cv::Point>;
template class lsfm::MEstimatorFit<float, Vec2i>;
template class lsfm::MEstimatorFit<float, cv::Point>;
template class lsfm::MEstimatorFitLine<float, Vec2i>;
template class lsfm::FitLine<lsfm::EigenFit<float, Vec2i>>;
template struct lsfm::IndexConvert<Vec2i>;
template struct lsfm::IndexConvert<cv::Point>;
template class lsfm::EsdSimple<int>;
template class lsfm::EsdDrawing<int>;
template class lsfm::EsdLinking<int>;
template class lsfm::EsdPattern<int>;
template class lsfm::SegmentSampler<Vec2i>;
template class lsfm::UniformSegmentSampler<Vec2i>;
template class lsfm::AdaptiveSegmentSampler<Vec2i>;
template class lsfm::NfaContrast<int, float, Vec2i>;
template class lsfm::NfaBinom<short, float, Vec2i>;
template class lsfm::NfaBinom2<short, float, Vec2i>;
template class lsfm::LineTracer<float>;
template class lsfm::GlobalThreshold<uchar>;
template class lsfm::LocalThreshold<uchar>;
template class lsfm::LocalThresholdTiles<uchar>;
template class lsfm::DynamicThreshold<uchar>;
template struct lsfm::SubPixelEstimator<float, int>;
template struct lsfm::PixelEstimator<float, Vec2i>;

namespace {

/// @brief Calls the member templates, which explicit instantiation leaves out.
void useMemberTemplates(const cv::Mat& img) {
  Nms nms;
  Gradient gradient;
  nms.process<Gradient>(img);
  nms.process<Gradient>(img, true);
  nms.processD<Gradient>(img);
  nms.process(gradient);
  nms.process(gradient, true);
  nms.process(gradient, 0.1, 0.2);
  nms.processD(gradient);

  Zc zc;
  Laplacian laplacian;
  zc.process<Laplacian>(img);
  zc.process(laplacian);
  zc.processG(laplacian, gradient);
  zc.processD(laplacian, gradient);

  const Fit fit;
  const std::vector<Vec2i> points;
  const std::vector<lsfm::index_type> indices;
  lsfm::Line<float> line;
  const cv::Mat weights;
  fit.apply(indices.begin(), indices.end(), line, weights);
  fit.apply(points.begin(), points.end(), line);
  fit.apply(points.begin(), points.end(), line, weights);
  fit.apply(points, line);
  fit.apply(points, line, weights);
  std::vector<lsfm::Line<float>> lines;
  std::vector<lsfm::LineSegment<float>> segments;
  fit.apply(lsfm::EdgeSegmentVector(), points, lines);
  fit.apply(lsfm::EdgeSegmentVector(), points, segments);

  std::vector<lsfm::index_type> out_indices;
  lsfm::IndexConvert<lsfm::index_type>::toIndexV(indices, out_indices, 1);
  lsfm::IndexConvert<lsfm::index_type>::toPointV(indices, out_indices, 1);
  lsfm::IndexConvert<lsfm::index_type>::toIndexV<std::vector<lsfm::index_type>, std::vector<lsfm::index_type>>(indices,
                                                                                                               1);
}

}  // namespace

// The member templates only have to compile; some of them reject empty input, so they are not run.
TEST(InstantiationTest, EveryMemberCompiles) { EXPECT_NE(&useMemberTemplates, nullptr); }
