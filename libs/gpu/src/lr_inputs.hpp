//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file lr_inputs.hpp
/// @brief What the left-right descriptors of `lib_gpu` read: the checks of their inputs, the helper of `lib_lfd` that
/// samples them on the CPU, and the regions a device samples.

#pragma once

#include "lr_kernel.hpp"
#include <geometry/line.hpp>
#include <gpu/lr_descriptor.hpp>
#include <lfd/LRDescriptor.hpp>
#include <opencv2/core/core.hpp>

#include <string>
#include <vector>

namespace lsfm {
namespace detail {

// The rows of one side of a line and their distance: the defaults of GchGradImgInterpolate's `size` and `step`.
constexpr unsigned int kLrSideWidth = 3;    ///< @brief The `size` of the helper, which gives a side two rows
constexpr unsigned int kLrRowDistance = 2;  ///< @brief The distance of the two rows in pixels
constexpr int kLrSideRows = 2;              ///< @brief The rows of a side

/// @brief The helper of `lib_lfd` for gradients of element type `G` and an image of element type `I`.
/// @tparam G Element type of the two gradients.
/// @tparam I Element type of the image.
template <class G, class I>
using LrHelper = GchGradImgInterpolate<float,
                                       kLrSideWidth,
                                       kLrRowDistance,
                                       RotationAlign<float>,
                                       FastRoundNearestInterpolator<float, G>,
                                       FastRoundNearestInterpolator<float, I>>;

/// @brief The creator of the descriptors on the CPU, for the element types of `LrHelper`.
/// @tparam G Element type of the two gradients.
/// @tparam I Element type of the image.
template <class G, class I>
using LrCreator = FdcGenericLR<float, LineSegment<float>, LrHelper<G, I>>;

static_assert(LrHelper<short, uchar>::numBands == kLrSideRows);
static_assert(2 * LrHelper<short, uchar>::dscSize == SwitchedLrDescriptor::kValues);

/// @brief The rows of one side of a line.
/// @param line The line.
/// @param spec Where its descriptor samples.
/// @param left Whether the side is the left one.
/// @return The rows.
[[nodiscard]] GradImgRows<float> lr_rows(const LineSegment2f& line, const LrSpec& spec, bool left);

/// @brief Refuse settings a descriptor cannot take.
/// @param who The class that got them, which starts the message.
/// @param spec The settings.
/// @throws std::invalid_argument When a value is not finite or `lstep` is not above 0.
void check_lr_spec(const std::string& who, const LrSpec& spec);

/// @brief Refuse images the descriptors cannot read, and lines whose sampled positions are not all defined.
/// @param who The class that got them, and which of its sides, which starts the message.
/// @param gx The gradient in x.
/// @param gy The gradient in y.
/// @param img The image.
/// @param lines The lines; without one the images may be empty.
/// @param spec Where the descriptors sample.
/// @throws std::invalid_argument When an image or a line is refused.
void check_lr_inputs(const std::string& who,
                     const cv::Mat& gx,
                     const cv::Mat& gy,
                     const cv::Mat& img,
                     const std::vector<LineSegment2f>& lines,
                     const LrSpec& spec);

/// @brief The regions of lines, as a device samples them.
/// @param lines The lines, which `check_lr_inputs` accepts.
/// @param spec Where the descriptors sample.
/// @return A region per line.
[[nodiscard]] std::vector<LrRegion> lr_regions(const std::vector<LineSegment2f>& lines, const LrSpec& spec);

/// @brief The images as the kernels take them.
/// @tparam G The element type of the gradients.
/// @tparam I The element type of the image.
/// @param gx The gradient in x.
/// @param gy The gradient in y.
/// @param img The image.
/// @return Views of the three, which have to outlive them.
template <class G, class I>
[[nodiscard]] LrImages<G, I> lr_images(const cv::Mat& gx, const cv::Mat& gy, const cv::Mat& img) {
  return {{gx.ptr<G>(), gx.step[0]}, {gy.ptr<G>(), gy.step[0]}, {img.ptr<I>(), img.step[0]}, gx.rows, gx.cols};
}

}  // namespace detail
}  // namespace lsfm
