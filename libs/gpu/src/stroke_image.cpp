//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include <gpu/detail/stroke_image.hpp>
#include <opencv2/imgproc.hpp>

namespace lsfm {
namespace detail {

cv::Mat stroke_image(const cv::Size& size) {
  cv::Mat image(size, CV_8UC1, cv::Scalar(128));
  cv::RNG rng(42);
  for (int i = 0; i != size.area() / kPixelsPerStroke + 1; ++i) {
    const cv::Point start(rng.uniform(0, size.width), rng.uniform(0, size.height));
    const cv::Point step(rng.uniform(-120, 121), rng.uniform(-120, 121));
    cv::line(image, start, start + step, cv::Scalar(rng.uniform(0, 256)), rng.uniform(1, 6), cv::LINE_8);
  }
  cv::Mat noise(size, CV_8UC1);
  rng.fill(noise, cv::RNG::UNIFORM, 0, 9);
  return image + noise;
}

}  // namespace detail
}  // namespace lsfm
