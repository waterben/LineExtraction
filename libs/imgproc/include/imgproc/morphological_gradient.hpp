//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file morphological_gradient.hpp
/// @brief Robust morphological gradient of gray and multi-channel images.
///
/// The computation behind RCMGradient (rcmg.hpp), which adds the options and the
/// Gradient interface.
/// @see A.N. Evans and X.U. Liu, "A Morphological Gradient Approach to Color
///      Edge Detection", IEEE Trans. Image Processing, 15(6), pp. 1454-1463, 2006.

#pragma once

#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <type_traits>
#include <vector>

namespace lsfm {
namespace detail {

/// @brief Robust morphological gradient with a square window.
///
/// The magnitude is the largest distance between any two pixels of the window. To suppress
/// noise, the two pixels that are furthest apart are removed first, `rejection` times.
/// The gradient components are the offset between the two pixels that remain furthest apart.
/// The distance does not tell which of them comes first, so the direction has no sign: the
/// offset always points to the right, or straight down. Where all pixels that remain are
/// equal, magnitude and components are 0.
/// Of several pairs with the same distance the first in reading order counts.
/// @tparam IT Channel type of the input image.
/// @tparam channels Number of channels of the input image.
/// @tparam GT Gradient component type.
/// @tparam MT Magnitude type.
template <class IT, int channels, class GT, class MT>
class MorphologicalGradient {
 public:
  /// @brief Type of the distances: exact for 8 bit images, wide enough for the squares of all others.
  using Distance =
      std::conditional_t<sizeof(IT) == 1, int, std::conditional_t<std::is_same_v<IT, float>, float, double>>;

  /// @brief Compute magnitude and gradient components.
  ///
  /// The window reaches from (mask - 1) / 2 pixels before to mask / 2 pixels behind the
  /// current pixel. The results are 0 where it would leave the image.
  /// @param img Input image.
  /// @param mag Output magnitude. For one channel this is the difference of the values, whatever the norm.
  /// @param gx Output x-component of the offset, in pixels.
  /// @param gy Output y-component of the offset, in pixels.
  /// @param mask Window size, at least 2.
  /// @param rejection Number of pairs to remove. At least one pair is always kept.
  /// @param norm Distance of two colors: cv::NORM_L1, cv::NORM_L2, cv::NORM_L2SQR or cv::NORM_INF.
  void compute(
      const cv::Mat& img, cv::Mat_<MT>& mag, cv::Mat_<GT>& gx, cv::Mat_<GT>& gy, int mask, int rejection, int norm) {
    CV_Assert(mask > 1);
    CV_Assert(norm == cv::NORM_L1 || norm == cv::NORM_L2 || norm == cv::NORM_L2SQR || norm == cv::NORM_INF);
    const cv::Mat_<Pixel> src = img;
    mag = cv::Mat_<MT>::zeros(src.size());
    gx = cv::Mat_<GT>::zeros(src.size());
    gy = cv::Mat_<GT>::zeros(src.size());
    if (src.rows < mask || src.cols < mask) return;

    mask_ = mask;
    pixels_ = mask * mask;
    // a round takes two pixels, and the last round needs two as well
    rounds_ = std::clamp(rejection, 0, pixels_ / 2 - 1) + 1;
    width_ = static_cast<std::size_t>(src.cols - mask) + 1;
    first_.resize(width_);
    second_.resize(width_);
    low_.resize(width_);
    high_.resize(width_);
    penalty_.assign(static_cast<std::size_t>(pixels_) * width_, Distance(0));
    if constexpr (channels > 1) preparePairs(src.cols);

    const int before = (mask - 1) / 2;
    for (int top = 0; top + mask <= src.rows; ++top) {
      if constexpr (channels > 1) {
        for (int row = top == 0 ? 0 : top + mask - 1; row < top + mask; ++row) updateDistances(src, row, norm);
      }
      if (rounds_ > 1) std::fill(penalty_.begin(), penalty_.end(), Distance(0));
      for (int round = 0; round < rounds_; ++round) {
        if (round > 0) removeFound();
        if constexpr (channels > 1)
          findFurthestPair(top);
        else
          findExtrema(src, top);
      }
      write(mag[top + before] + before, gx[top + before] + before, gy[top + before] + before, norm);
    }
  }

 private:
  using Pixel = cv::Vec<IT, channels>;

  /// @brief Two pixels of the window, numbered in reading order, and where their distance is stored.
  struct Pair {
    int first;           ///< @brief Number of the first pixel.
    int second;          ///< @brief Number of the second pixel.
    int row;             ///< @brief Row of the first pixel in the window.
    std::size_t offset;  ///< @brief Start of the distances of this offset, shifted to the first pixel's column.
  };

  /// @brief Offset between two pixels. Windows that overlap share the distances of an offset.
  struct Offset {
    int dx;  ///< @brief Columns from the first to the second pixel.
    int dy;  ///< @brief Rows from the first to the second pixel.
  };

  /// @brief More than any distance or value, so that a removed pixel never wins. Adding it is cheaper than a branch.
  static constexpr Distance kRemoved = std::numeric_limits<Distance>::has_infinity
                                           ? std::numeric_limits<Distance>::infinity()
                                           : std::numeric_limits<Distance>::max() / 4;

  int mask_ = 0;           ///< @brief Window size.
  int pixels_ = 0;         ///< @brief Pixels in the window.
  int rounds_ = 0;         ///< @brief Searches per window, the last one gives the result.
  std::size_t width_ = 0;  ///< @brief Windows per row.
  std::size_t cols_ = 0;   ///< @brief Length of a row of distances.

  // One value per window of the current row.
  std::vector<int> first_{};      ///< @brief Pixel found: the lowest value, or the first of the pair.
  std::vector<int> second_{};     ///< @brief Pixel found: the highest value, or the second of the pair.
  std::vector<Distance> low_{};   ///< @brief Lowest value, one channel only.
  std::vector<Distance> high_{};  ///< @brief Highest value, or the distance of the pair.
  std::vector<Distance>
      penalty_{};  ///< @brief For each pixel of the window a row of 0, or kRemoved once it is removed.

  std::vector<Pair> pairs_{};          ///< @brief All pairs of the window in reading order.
  std::vector<Offset> offsets_{};      ///< @brief All offsets that occur in the window.
  std::vector<Distance> distances_{};  ///< @brief Last mask_ rows of the distances for every offset.

  Distance* penaltyRow(int pixel) { return penalty_.data() + static_cast<std::size_t>(pixel) * width_; }

  void preparePairs(int cols) {
    cols_ = static_cast<std::size_t>(cols);
    offsets_.clear();
    pairs_.clear();
    for (int dy = 0; dy < mask_; ++dy)
      for (int dx = dy == 0 ? 1 : 1 - mask_; dx < mask_; ++dx) offsets_.push_back({dx, dy});
    const std::size_t block = static_cast<std::size_t>(mask_) * cols_;
    distances_.assign(offsets_.size() * block, Distance(0));

    for (int first = 0; first < pixels_; ++first) {
      for (int second = first + 1; second < pixels_; ++second) {
        const int dy = second / mask_ - first / mask_;
        const int dx = second % mask_ - first % mask_;
        // row 0 holds the offsets 1 .. mask - 1, every other row 1 - mask .. mask - 1
        const int index = dy == 0 ? dx - 1 : dy * (2 * mask_ - 1) + dx - 1;
        pairs_.push_back({first, second, first / mask_,
                          static_cast<std::size_t>(index) * block + static_cast<std::size_t>(first % mask_)});
      }
    }
  }

  template <int NORM>
  static Distance distance(const Pixel& a, const Pixel& b) {
    Distance sum = 0;
    for (int c = 0; c < channels; ++c) {
      const Distance d = static_cast<Distance>(a[c]) - static_cast<Distance>(b[c]);
      if constexpr (NORM == cv::NORM_L1)
        sum += std::abs(d);
      else if constexpr (NORM == cv::NORM_INF)
        sum = std::max(sum, static_cast<Distance>(std::abs(d)));
      else
        sum += d * d;
    }
    return sum;
  }

  /// @brief Compute the distances whose second pixel is in the given row of the image.
  /// @param src Input image.
  /// @param row Row of the image.
  /// @param norm cv::NORM_* type of the distance.
  void updateDistances(const cv::Mat_<Pixel>& src, int row, int norm) {
    if (norm == cv::NORM_L1)
      updateDistances<cv::NORM_L1>(src, row);
    else if (norm == cv::NORM_INF)
      updateDistances<cv::NORM_INF>(src, row);
    else
      updateDistances<cv::NORM_L2SQR>(src, row);
  }

  template <int NORM>
  void updateDistances(const cv::Mat_<Pixel>& src, int row) {
    Distance* block = distances_.data();
    for (const Offset& offset : offsets_) {
      const int anchor = row - offset.dy;
      if (anchor >= 0) {
        Distance* out = block + static_cast<std::size_t>(anchor % mask_) * cols_;
        const Pixel* a = src[anchor];
        const Pixel* b = src[row];
        const int end = src.cols - std::max(offset.dx, 0);
        for (int x = std::max(-offset.dx, 0); x < end; ++x) out[x] = distance<NORM>(a[x], b[x + offset.dx]);
      }
      block += static_cast<std::size_t>(mask_) * cols_;
    }
  }

  void removeFound() {
    for (std::size_t x = 0; x < width_; ++x) {
      penaltyRow(first_[x])[x] = kRemoved;
      penaltyRow(second_[x])[x] = kRemoved;
    }
  }

  /// @brief Find the pair with the largest distance among the pixels that are left.
  /// @param top First row of the window.
  void findFurthestPair(int top) {
    std::fill(high_.begin(), high_.end(), Distance(-1));
    Distance* high = high_.data();
    int* first = first_.data();
    int* second = second_.data();
    for (const Pair& pair : pairs_) {
      const Distance* dist =
          distances_.data() + pair.offset + static_cast<std::size_t>((top + pair.row) % mask_) * cols_;
      const Distance* penalty_first = penaltyRow(pair.first);
      const Distance* penalty_second = penaltyRow(pair.second);
      const int i = pair.first;
      const int j = pair.second;
      for (std::size_t x = 0; x < width_; ++x) {
        const Distance v = dist[x] - penalty_first[x] - penalty_second[x];
        const bool further = v > high[x];
        high[x] = further ? v : high[x];
        first[x] = further ? i : first[x];
        second[x] = further ? j : second[x];
      }
    }
  }

  /// @brief Find the lowest and the highest value among the pixels that are left.
  ///
  /// For one channel these two are the pair that is furthest apart.
  /// @param src Input image.
  /// @param top First row of the window.
  void findExtrema(const cv::Mat_<Pixel>& src, int top) {
    // half of the penalty lies beyond every value, but before every value of a removed pixel
    std::fill(low_.begin(), low_.end(), kRemoved / 2);
    std::fill(high_.begin(), high_.end(), -kRemoved / 2);
    Distance* low = low_.data();
    Distance* high = high_.data();
    int* first = first_.data();
    int* second = second_.data();
    for (int i = 0; i < pixels_; ++i) {
      const IT* value = src[top + i / mask_][i % mask_].val;
      const Distance* penalty = penaltyRow(i);
      for (std::size_t x = 0; x < width_; ++x) {
        const Distance v = static_cast<Distance>(value[x]);
        const bool lower = v + penalty[x] < low[x];
        const bool higher = v - penalty[x] > high[x];
        low[x] = lower ? v : low[x];
        first[x] = lower ? i : first[x];
        high[x] = higher ? v : high[x];
        second[x] = higher ? i : second[x];
      }
    }
  }

  void write(MT* mag, GT* gx, GT* gy, int norm) const {
    for (std::size_t x = 0; x < width_; ++x) {
      Distance dist = high_[x];
      if constexpr (channels == 1) dist -= low_[x];
      if (!(dist > 0)) continue;
      if (channels > 1 && norm == cv::NORM_L2)
        mag[x] = static_cast<MT>(std::sqrt(static_cast<double>(dist)));
      else
        mag[x] = static_cast<MT>(dist);
      int dx = second_[x] % mask_ - first_[x] % mask_;
      int dy = second_[x] / mask_ - first_[x] / mask_;
      if (dx < 0 || (dx == 0 && dy < 0)) {
        dx = -dx;
        dy = -dy;
      }
      gx[x] = static_cast<GT>(dx);
      gy[x] = static_cast<GT>(dy);
    }
  }
};

}  // namespace detail
}  // namespace lsfm
