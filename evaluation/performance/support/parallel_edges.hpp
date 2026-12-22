/// @file parallel_edges.hpp
/// @brief The multi-threaded CPU baseline of the edge source of the line detectors

#pragma once

#include "evaluation/performance/support/parallel_bands.hpp"
#include <edge/edge_source.hpp>
#include <opencv2/core.hpp>

#include <algorithm>
#include <cstddef>
#include <memory>
#include <vector>

namespace lsfm::perf {

/// @brief A gradient edge source that spreads its image over all cores, one horizontal band per OpenCV thread
///
/// Each band is processed by a CPU source of its own, as a region of the image, so the derivatives at the band's edges
/// see the rows around it. The region has as many extra rows as the suppression leaves out at its border. The results
/// are put together in full images, in parallel too, and equal those of the CPU source, the order of the seeds
/// included. It takes the CPU source's place as the edge source type of a line detector.
///
/// `responseFilter()` and `pixelExtractor()` hold the options but no results.
/// @tparam CPU An `EdgeSourceGRAD` of a `DerivativeGradient`
template <class CPU>
class ParallelEdgeSource : public CPU {
 public:
  using CPU::CPU;

  /// @brief Compute the edges of an image in parallel bands
  /// @param img The image
  void process(const cv::Mat& img) override {
    const int border = this->pixelExtractor().border();
    // A band is higher than the border, so that no two bands share a border row of the image.
    const int bands = std::max(1, std::min(bandCount(img.rows), img.rows / (border + 1)));
    const auto options = this->values();
    while (parts_.size() < static_cast<std::size_t>(bands)) parts_.push_back(std::make_unique<CPU>());
    parts_.resize(static_cast<std::size_t>(bands));
    for (const auto& part : parts_) part->value(options);

    direction_.release();
    gx_.create(img.size(), cv::DataType<typename CPU::EdgeResponseFilter::grad_type>::type);
    gy_.create(img.size(), gx_.type());
    magnitude_.create(img.size(), cv::DataType<typename CPU::EdgeResponseFilter::mag_type>::type);
    direction_map_.create(img.size(), CV_8SC1);

    cv::parallel_for_(cv::Range(0, bands), [&](const cv::Range& range) {
      for (int band = range.start; band < range.end; ++band) {
        const Rows rows = rowsOf(band, img.rows, border);
        CPU& part = *parts_[static_cast<std::size_t>(band)];
        part.process(img.rowRange(rows.top, rows.bottom));
        copyRows(part.gx(), rows, gx_);
        copyRows(part.gy(), rows, gy_);
        copyRows(part.magnitude(), rows, magnitude_);
        copyRows(part.directionMap(), rows, direction_map_);
      }
    });

    magnitude_max_ = 0.0;
    seeds_.clear();
    for (int band = 0; band < bands; ++band) {
      const CPU& part = *parts_[static_cast<std::size_t>(band)];
      magnitude_max_ = std::max(magnitude_max_, part.magnitudeMax());
      const auto offset =
          static_cast<index_type>(rowsOf(band, img.rows, border).top) * static_cast<index_type>(img.cols);
      for (const index_type seed : part.seeds()) seeds_.push_back(seed + offset);
    }
  }

  /// @brief All results of the filters
  /// @return `gx`, `gy`, `mag` and `dir` with their ranges
  FilterResults results() const override {
    const auto& gradient = this->responseFilter();
    FilterResults ret;
    ret["gx"] = FilterData(gx_, gradient.gradientRange());
    ret["gy"] = FilterData(gy_, gradient.gradientRange());
    ret["mag"] = FilterData(magnitude_, gradient.magnitudeRange());
    ret["dir"] = FilterData(direction(), gradient.directionRange());
    return ret;
  }

  /// @brief The x derivative
  /// @return The image
  cv::Mat gx() const override { return gx_; }

  /// @brief The y derivative
  /// @return The image
  cv::Mat gy() const override { return gy_; }

  /// @brief The magnitude
  /// @return The image
  cv::Mat magnitude() const override { return magnitude_; }

  /// @brief The largest magnitude inside the border
  /// @return The maximum
  double magnitudeMax() const override { return magnitude_max_; }

  /// @brief The direction, computed when first read
  /// @return The image
  cv::Mat direction() const override {
    if (!direction_.empty() || gx_.empty()) return direction_;
    for (std::size_t band = 0; band < parts_.size(); ++band) {
      const cv::Mat part = parts_[band]->direction();
      if (direction_.empty()) direction_.create(gx_.size(), part.type());
      copyRows(part, rowsOf(static_cast<int>(band), gx_.rows, this->pixelExtractor().border()), direction_);
    }
    return direction_;
  }

  /// @brief The direction map
  /// @return A `CV_8S` image, negative where no edge is
  cv::Mat directionMap() const override { return direction_map_; }

  /// @brief The seeds
  /// @return Their linear indices, row by row
  const IndexVector& seeds() const override { return seeds_; }

 private:
  /// @brief The rows of a band: its own are `first` to `last`, and its source reads `top` to `bottom`
  struct Rows {
    int first{0};
    int last{0};
    int top{0};
    int bottom{0};
  };

  Rows rowsOf(int band, int rows, int border) const {
    const auto bands = static_cast<int>(parts_.size());
    Rows result;
    result.first = rows * band / bands;
    result.last = rows * (band + 1) / bands;
    result.top = std::max(0, result.first - border);
    result.bottom = std::min(rows, result.last + border);
    return result;
  }

  static void copyRows(const cv::Mat& part, const Rows& rows, cv::Mat& whole) {
    cv::Mat out = whole.rowRange(rows.first, rows.last);
    part.rowRange(rows.first - rows.top, rows.last - rows.top).copyTo(out);
  }

  std::vector<std::unique_ptr<CPU>> parts_{};
  cv::Mat gx_{};
  cv::Mat gy_{};
  cv::Mat magnitude_{};
  mutable cv::Mat direction_{};
  cv::Mat direction_map_{};
  IndexVector seeds_{};
  double magnitude_max_{0.0};
};

}  // namespace lsfm::perf
