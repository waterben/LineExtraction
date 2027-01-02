//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file chain_edges.hpp
/// @brief The edge settings of the line chains, for the CPU and the device path alike.

#pragma once

#include <gpu/detail/line_chains.hpp>
#include <opencv2/core.hpp>

namespace lsfm {
namespace detail {

/// @brief The kernels and the absolute thresholds that belong to settings.
struct ChainEdgeSetup {
  cv::Mat derivative{};  ///< @brief The derivative kernel, 1-D
  cv::Mat smoothing{};   ///< @brief The smoothing kernel, 1-D
  int low = 0;           ///< @brief A pixel can be an edge where its squared magnitude is above this
  int high = 0;          ///< @brief A chain needs a pixel whose squared magnitude is above this
};

/// @brief The setup of the edges for settings.
/// @param settings The relative thresholds and the taps of the kernel.
/// @return The kernels and the thresholds.
/// @throws cv::Exception For a kernel size other than 3, 5 and 7.
[[nodiscard]] ChainEdgeSetup chain_edge_setup(const ChainSettings& settings);

/// @brief Refuse an image the detector does not take.
/// @param image The image.
/// @throws cv::Exception For an image that is empty, not `CV_8UC1` or longer than 32767 pixels on a side.
void check_chain_image(const cv::Mat& image);

/// @brief Refuse settings the split does not take.
/// @param settings The settings.
/// @throws cv::Exception When `min_pixels` is below 2 or `error_distance` is below 0.
void check_split_settings(const ChainSettings& settings);

/// @brief Refuse a gap the linking does not take.
/// @param max_gap The most missing pixels.
/// @throws cv::Exception When it is negative or above 32767.
void check_max_gap(int max_gap);

/// @brief Whether an image is too small for the suppression, which reads the pixels around an edge.
/// @param image The image.
/// @return True for fewer than three rows or columns; such an image has no edge pixel.
[[nodiscard]] inline bool is_all_frame(const cv::Mat& image) { return image.rows < 3 || image.cols < 3; }

/// @brief The same for the size of an image.
/// @param size The size.
/// @return True for fewer than three rows or columns.
[[nodiscard]] inline bool is_all_frame(const cv::Size& size) { return size.height < 3 || size.width < 3; }

}  // namespace detail
}  // namespace lsfm
