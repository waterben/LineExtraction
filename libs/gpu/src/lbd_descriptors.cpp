//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "lbd_descriptors.hpp"

namespace lsfm {
namespace detail {

cv::Mat lbd_descriptors(const LbdBands<float>& bands, const cv::Mat& sums) {
  cv::Mat descriptors(sums.size(), CV_32FC1);
  for (int row = 0; row != sums.rows; ++row) bands.descriptor(sums.ptr<float>(row), descriptors.ptr<float>(row));
  return descriptors;
}

}  // namespace detail
}  // namespace lsfm
