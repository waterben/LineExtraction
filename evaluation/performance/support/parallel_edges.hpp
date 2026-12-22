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
/// included. The derivatives and the direction are put together when first read, since most detectors read neither. It
/// takes the CPU source's place as the edge source type of a line detector.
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
    size_ = img.size();
    border_ = this->pixelExtractor().border();
    // A band is higher than the border, so that no two bands share a border row of the image.
    const int bands = std::max(1, std::min(bandCount(img.rows), img.rows / (border_ + 1)));
    const auto options = this->values();
    while (parts_.size() < static_cast<std::size_t>(bands)) parts_.push_back(std::make_unique<CPU>());
    parts_.resize(static_cast<std::size_t>(bands));
    for (const auto& part : parts_) part->value(options);

    gx_.release();
    gy_.release();
    direction_.release();
    magnitude_.create(size_, cv::DataType<typename CPU::EdgeResponseFilter::mag_type>::type);
    direction_map_.create(size_, CV_8SC1);
    forEachPart([&](CPU& part, const Rows& rows, std::size_t /*band*/) {
      part.process(img.rowRange(rows.top, rows.bottom));
      copyRows(part.magnitude(), rows, magnitude_);
      copyRows(part.directionMap(), rows, direction_map_);
    });

    magnitude_max_ = 0.0;
    std::vector<std::size_t> starts;
    std::size_t count = 0;
    for (const auto& part : parts_) {
      magnitude_max_ = std::max(magnitude_max_, part->magnitudeMax());
      starts.push_back(count);
      count += part->seeds().size();
    }
    seeds_.resize(count);
    forEachPart([&](const CPU& part, const Rows& rows, std::size_t band) {
      const index_type offset = static_cast<index_type>(rows.top) * static_cast<index_type>(size_.width);
      std::transform(part.seeds().begin(), part.seeds().end(),
                     seeds_.begin() + static_cast<IndexVector::difference_type>(starts[band]),
                     [offset](index_type seed) { return seed + offset; });
    });
  }

  /// @brief All results of the filters
  /// @return `gx`, `gy`, `mag` and `dir` with their ranges
  FilterResults results() const override {
    const auto& gradient = this->responseFilter();
    FilterResults ret;
    ret["gx"] = FilterData(gx(), gradient.gradientRange());
    ret["gy"] = FilterData(gy(), gradient.gradientRange());
    ret["mag"] = FilterData(magnitude_, gradient.magnitudeRange());
    ret["dir"] = FilterData(direction(), gradient.directionRange());
    return ret;
  }

  /// @brief The x derivative
  /// @return The image
  cv::Mat gx() const override {
    return assembled(gx_, [](const CPU& part) { return part.gx(); });
  }

  /// @brief The y derivative
  /// @return The image
  cv::Mat gy() const override {
    return assembled(gy_, [](const CPU& part) { return part.gy(); });
  }

  /// @brief The magnitude
  /// @return The image
  cv::Mat magnitude() const override { return magnitude_; }

  /// @brief The largest magnitude inside the border
  /// @return The maximum
  double magnitudeMax() const override { return magnitude_max_; }

  /// @brief The direction, computed when first read
  /// @return The image
  cv::Mat direction() const override {
    return assembled(direction_, [](const CPU& part) { return part.direction(); });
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

  Rows rowsOf(int band) const {
    const auto bands = static_cast<int>(parts_.size());
    Rows result;
    result.first = size_.height * band / bands;
    result.last = size_.height * (band + 1) / bands;
    result.top = std::max(0, result.first - border_);
    result.bottom = std::min(size_.height, result.last + border_);
    return result;
  }

  /// @brief Call function(source of the band, its rows, its number) for every band in parallel
  template <class Function>
  void forEachPart(const Function& function) const {
    cv::parallel_for_(cv::Range(0, static_cast<int>(parts_.size())), [&](const cv::Range& range) {
      for (int band = range.start; band < range.end; ++band) {
        const auto index = static_cast<std::size_t>(band);
        function(*parts_[index], rowsOf(band), index);
      }
    });
  }

  /// @brief Put a result of the bands together when it is first read
  template <class Getter>
  const cv::Mat& assembled(cv::Mat& cache, const Getter& getter) const {
    if (!cache.empty() || parts_.empty()) return cache;
    cache.create(size_, getter(*parts_.front()).type());
    forEachPart([&](const CPU& part, const Rows& rows, std::size_t /*band*/) { copyRows(getter(part), rows, cache); });
    return cache;
  }

  static void copyRows(const cv::Mat& part, const Rows& rows, cv::Mat& whole) {
    cv::Mat out = whole.rowRange(rows.first, rows.last);
    part.rowRange(rows.first - rows.top, rows.last - rows.top).copyTo(out);
  }

  std::vector<std::unique_ptr<CPU>> parts_{};
  cv::Size size_{};  // of the last image
  int border_{0};    // of its suppression
  mutable cv::Mat gx_{};
  mutable cv::Mat gy_{};
  cv::Mat magnitude_{};
  mutable cv::Mat direction_{};
  cv::Mat direction_map_{};
  IndexVector seeds_{};
  double magnitude_max_{0.0};
};

}  // namespace lsfm::perf
