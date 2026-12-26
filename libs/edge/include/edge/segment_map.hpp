//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file segment_map.hpp
/// @brief Image that labels each pixel with its edge segment.

#pragma once

#include <edge/edge_segment.hpp>
#include <edge/index.hpp>
#include <opencv2/core.hpp>

#include <cstddef>
#include <stdexcept>
#include <string>

namespace lsfm {

/// @brief Labels each pixel with the index of its edge segment.
///
/// A segment covers the positions EdgeSegment::begin() up to, not including, EdgeSegment::end() of `indexes`, and
/// each of these is the linear index `row * cols + col` of a pixel. Where two segments share a pixel, the one later
/// in `segments` wins.
///
/// @param segments Edge segments, ranges of `indexes`.
/// @param indexes Linear pixel indexes of the segments.
/// @param size Size of the image the indexes refer to.
/// @return Image of type CV_32SC1 and of `size`, holding the index of the segment in `segments` for each of its
/// pixels and -1 outside every segment.
/// @throws std::out_of_range If a segment ends beyond `indexes` or one of its pixels lies outside the image.
[[nodiscard]] inline cv::Mat segmentMap(const EdgeSegmentVector& segments,
                                        const IndexVector& indexes,
                                        const cv::Size& size) {
  cv::Mat map(size, CV_32SC1, cv::Scalar(-1));
  const index_type pixels = map.total();
  int label = 0;
  for (const EdgeSegment& segment : segments) {
    if (segment.end() > indexes.size())
      throw std::out_of_range("segmentMap: segment " + std::to_string(label) + " ends at " +
                              std::to_string(segment.end()) + " of " + std::to_string(indexes.size()) + " indexes");
    for (std::size_t i = segment.begin(); i < segment.end(); ++i) {
      const index_type pixel = indexes[i];
      if (pixel >= pixels)
        throw std::out_of_range("segmentMap: pixel " + std::to_string(pixel) + " lies outside an image of " +
                                std::to_string(pixels) + " pixels");
      set<int>(map, pixel, label);
    }
    ++label;
  }
  return map;
}

}  // namespace lsfm
