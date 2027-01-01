//*****************************************************************************************
/// \copyright (c) 2016-2026 Manuel Lange & Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
// The weights and the descriptor in LbdBands are adapted from LineDescriptor.cpp of Lilian Zhang's
// LBD code, in the version ported to OpenCV by Manuele Tamburrano and Stefano Fabri
// (https://github.com/mtamburrano/LBD_Descriptor), which is distributed under this license:
//
// Copyright (C) 2011-2012, Lilian Zhang, all rights reserved.
// Copyright (C) 2013, Manuele Tamburrano, Stefano Fabri, all rights reserved.
// Third party copyrights are property of their respective owners.
//
// Redistribution and use in source and binary forms, with or without modification,
// are permitted provided that the following conditions are met:
//
//   * Redistributions of source code must retain the above copyright notice,
//     this list of conditions and the following disclaimer.
//
//   * Redistributions in binary form must reproduce the above copyright notice,
//     this list of conditions and the following disclaimer in the documentation
//     and/or other materials provided with the distribution.
//
//   * The name of the copyright holders may not be used to endorse or promote products
//     derived from this software without specific prior written permission.
//
// This software is provided by the copyright holders and contributors "as is" and
// any express or implied warranties, including, but not limited to, the implied
// warranties of merchantability and fitness for a particular purpose are disclaimed.
// In no event shall the Intel Corporation or contributors be liable for any direct,
// indirect, incidental, special, exemplary, or consequential damages
// (including, but not limited to, procurement of substitute goods or services;
// loss of use, data, or profits; or business interruption) however caused
// and on any theory of liability, whether in contract, strict liability,
// or tort (including negligence or otherwise) arising in any way out of
// the use of this software, even if advised of the possibility of such damage.
//*****************************************************************************************
/// @file lbd_bands.hpp
/// @brief The parts of the LBD descriptor that do not read the image: where a line's region starts, the weights of its
/// rows, and the step from the sums of its bands to the descriptor.
///
/// Part of the LBD implementation of FeatureDescriptorLBD.hpp, adapted from Lilian Zhang's work, and kept apart from
/// it so that an implementation that samples the image elsewhere, such as on a GPU, gives the same descriptor.

#pragma once

#include <geometry/point.hpp>
#include <opencv2/core/core.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace lsfm {
namespace detail {

/// @brief The bands of an LBD support region and how their sums become a descriptor.
/// @tparam FT Float type of the computation
template <class FT>
class LbdBands {
 public:
  static constexpr int kValuesPerBand = 8;  ///< @brief The values of a descriptor, and the sums, per band

  /// @brief Compute the weights of a region.
  /// @param bands The number of bands, at least 1.
  /// @param band_width The number of rows of a band, at least 1.
  LbdBands(int bands, int band_width)
      : bands_(bands),
        band_width_(band_width),
        local_(gaussian(3 * band_width, static_cast<FT>(band_width * 2 + 1) / static_cast<FT>(2))),
        global_(gaussian(bands * band_width, static_cast<FT>(bands * band_width) / static_cast<FT>(2))) {}

  /// @brief The number of bands.
  /// @return The number the region was made with.
  [[nodiscard]] int bands() const { return bands_; }

  /// @brief The number of rows of a band.
  /// @return The width the region was made with.
  [[nodiscard]] int band_width() const { return band_width_; }

  /// @brief The number of rows of the region.
  /// @return The bands times their width.
  [[nodiscard]] int rows() const { return bands_ * band_width_; }

  /// @brief The number of values of a descriptor, which is also the number of band sums.
  /// @return The bands times `kValuesPerBand`.
  [[nodiscard]] int size() const { return bands_ * kValuesPerBand; }

  /// @brief The weights of the rows a band sums: those of the band before it, its own and those of the band after it.
  /// @return Three times the band width, in the order of the rows.
  [[nodiscard]] const std::vector<FT>& local_weights() const { return local_; }

  /// @brief The weight of each row of the region.
  /// @return One weight per row.
  [[nodiscard]] const std::vector<FT>& global_weights() const { return global_; }

  /// @brief The position of the first sample of a line's region.
  /// @tparam GT Type of the line segment
  /// @param line The line segment.
  /// @param length The number of samples along the line.
  /// @return The first sample of the first row; the samples of a row are one line direction apart, and a row is one
  /// line direction, turned from the x axis towards the y axis, from the row before it.
  template <class GT>
  [[nodiscard]] Vec2<FT> first_sample(const GT& line, int length) const {
    return line.line2world(Vec2<FT>(-static_cast<FT>(length - 1) / 2, -static_cast<FT>(rows() - 1) / 2),
                           line.centerPoint());
  }

  /// @brief Make the descriptor of a line from the sums of its bands.
  /// @param sums `size()` values: for each of eight quantities one sum per band. The quantities are, of the gradient
  /// along the line, the positive part, the negative part and the squares of both, then the same of the gradient
  /// across the line.
  /// @param[out] dst Room for `size()` values. For a region without a gradient they are all 0.
  void descriptor(const FT* sums, FT* dst) const {
    // The first and the last band have one neighbor and sum the rows of two bands, the others those of three.
    const FT inv_two = 1 / static_cast<FT>(band_width_ * 2);
    const FT inv_three = 1 / static_cast<FT>(band_width_ * 3);
    for (int band = 0; band < bands_; ++band) {
      const FT inv = band == 0 || band == bands_ - 1 ? inv_two : inv_three;
      FT* const values = dst + band * kValuesPerBand;
      // The rows of `sums`: positive and negative part along the line, their squares, and the same across it.
      set_mean_and_deviation(sums[band], sums[2 * bands_ + band], inv, values[0], values[4]);
      set_mean_and_deviation(sums[bands_ + band], sums[3 * bands_ + band], inv, values[1], values[5]);
      set_mean_and_deviation(sums[4 * bands_ + band], sums[6 * bands_ + band], inv, values[2], values[6]);
      set_mean_and_deviation(sums[5 * bands_ + band], sums[7 * bands_ + band], inv, values[3], values[7]);
    }

    // Normalize the means (values 0 to 3 of a band) and the standard deviations (4 to 7) separately.
    FT sum_means = 0;
    FT sum_deviations = 0;
    for (int band = 0; band < bands_; ++band) {
      const FT* const values = dst + band * kValuesPerBand;
      for (int k = 0; k < 4; ++k) sum_means += values[k] * values[k];
      for (int k = 4; k < 8; ++k) sum_deviations += values[k] * values[k];
    }
    const FT inv_means = (sum_means > 0) ? static_cast<FT>(1) / static_cast<FT>(sqrt(sum_means)) : 0;
    const FT inv_deviations = (sum_deviations > 0) ? static_cast<FT>(1) / static_cast<FT>(sqrt(sum_deviations)) : 0;
    for (int band = 0; band < bands_; ++band) {
      FT* const values = dst + band * kValuesPerBand;
      for (int k = 0; k < 4; ++k) values[k] *= inv_means;
      for (int k = 4; k < 8; ++k) values[k] *= inv_deviations;
    }

    // To reduce the influence of non-linear illumination no value of the unit vector stays above a threshold; Z. Wang
    // found 0.4 empirically.
    cv::Mat descriptor(1, size(), cv::DataType<FT>::type, dst);
    descriptor.setTo(kClipThreshold, descriptor > kClipThreshold);
    // The sums of a segment shorter than a pixel, or of a region without a gradient, are all 0 and stay so.
    const double norm = cv::norm(descriptor, cv::NORM_L2);
    if (norm > 0) descriptor *= 1.0 / static_cast<FT>(norm);
  }

 private:
  /// @brief Maximum value before the last normalization.
  static constexpr FT kClipThreshold = FT(0.4);

  /// @brief The weights exp(-(i - size / 2)^2 / (2 sigma^2)).
  /// @param size Number of weights
  /// @param sigma Standard deviation of the Gaussian, in rows
  /// @return The weights of the rows 0 to size - 1
  static std::vector<FT> gaussian(int size, FT sigma) {
    std::vector<FT> weights(static_cast<std::size_t>(size));
    const FT center = static_cast<FT>(size) / static_cast<FT>(2);
    const FT factor = static_cast<FT>(-1) / (static_cast<FT>(2) * sigma * sigma);
    for (int i = 0; i != size; ++i) {
      const FT distance = static_cast<FT>(i) - center;
      weights[static_cast<std::size_t>(i)] = static_cast<FT>(exp(static_cast<double>(distance * distance * factor)));
    }
    return weights;
  }

  /// @brief The mean and the standard deviation from a sum and a sum of squares.
  /// @param sum Sum of the values
  /// @param squares Sum of the squared values
  /// @param inv One over the number of values
  /// @param[out] mean Mean of the values
  /// @param[out] deviation Standard deviation of the values
  static void set_mean_and_deviation(FT sum, FT squares, FT inv, FT& mean, FT& deviation) {
    mean = sum * inv;
    deviation = static_cast<FT>(sqrt(std::max(FT(0), squares * inv - mean * mean)));
  }

  int bands_;               ///< @brief Number of bands
  int band_width_;          ///< @brief Rows of a band
  std::vector<FT> local_;   ///< @brief Weights of the rows a band sums
  std::vector<FT> global_;  ///< @brief Weights of the rows of the region
};

}  // namespace detail
}  // namespace lsfm
