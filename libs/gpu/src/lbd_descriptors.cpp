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
  // `sums` has no columns either where it is a range of no rows.
  cv::Mat descriptors(sums.rows, bands.size(), CV_32FC1);
  // A descriptor takes about 2 microseconds, so those of a frame would take milliseconds one after the other.
  cv::parallel_for_(cv::Range(0, sums.rows), [&](const cv::Range& rows) {
    for (int row = rows.start; row != rows.end; ++row) {
      bands.descriptor(sums.ptr<float>(row), descriptors.ptr<float>(row));
    }
  });
  return descriptors;
}

}  // namespace detail
}  // namespace lsfm
