/// @file parallel_frequency.hpp
/// @brief The multi-threaded CPU baseline of the frequency-domain operators:
/// the Log-Gabor quadrature filter and phase congruency with their transforms
/// and their per-pixel work spread over threads

#pragma once

#include "evaluation/performance/support/parallel_bands.hpp"
#include <gpu/detail/frequency_bank.hpp>
#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>

namespace lsfm::perf {

/// @brief Applies a filter bank of lib_gpu to 8-bit images on all CPU threads
///
/// The CPU classes (QuadratureLGF, PCLgf and PCSqf) run on one thread. This
/// computes the same results from the same filters: each transform is a
/// parallelDft and every per-pixel step runs in horizontal bands. The median
/// of the noise estimate is the only serial step besides parallelDft's
/// transposes. The buffers are kept between images of the bank's size.
class ParallelFrequencyFilter {
 public:
  /// @brief Takes the filters to apply
  /// @param bank A quadrature or a phase congruency bank for one image size
  explicit ParallelFrequencyFilter(detail::FrequencyBank bank) : bank_(std::move(bank)) {}

  /// @brief Filters an image of the bank's size
  /// @param img A CV_8UC1 image
  void process(const cv::Mat& img) {
    CV_Assert(img.type() == CV_8UC1 && img.size() == bank_.image);
    img.convertTo(padded_, CV_32F);
    cv::copyMakeBorder(padded_, padded_, 0, bank_.dft.height - img.rows, 0, bank_.dft.width - img.cols,
                       cv::BORDER_REPLICATE);
    complex_.create(bank_.dft, CV_32FC2);
    forEachRowBand(bank_.dft.height, [&](const cv::Range& rows) {
      cv::Mat out = complex_.rowRange(rows);
      cv::insertChannel(cv::Mat::zeros(out.size(), CV_32F), out, 1);
      cv::insertChannel(padded_.rowRange(rows), out, 0);
    });
    parallelDft(complex_, spectrum_, buffers_);

    float threshold = 0;
    for (std::size_t s = 0; s != bank_.scales.size(); ++s) {
      respond(bank_.scales[s]);
      accumulate(s == 0);
      if (s == 0 && bank_.congruency) {
        threshold = detail::noise_threshold(sum_amplitude_, static_cast<int>(bank_.scales.size()), *bank_.congruency);
      }
    }
    combine(threshold);
  }

  /// @brief The even response, summed over the scales
  /// @return A CV_32F image, overwritten by the next process
  const cv::Mat& even() const { return even_; }

  /// @brief The odd response, summed over the scales
  /// @param ox Its x component, overwritten by the next process
  /// @param oy Its y component, overwritten by the next process
  void odd(cv::Mat& ox, cv::Mat& oy) const {
    ox = ox_;
    oy = oy_;
  }

  /// @brief What a line detector thresholds
  /// @return The phase congruency for a phase congruency bank, else the odd
  /// magnitude; a CV_32F image, overwritten by the next process
  const cv::Mat& magnitude() const { return magnitude_; }

 private:
  /// @brief Calls work(rows) for one band of rows per thread, in parallel
  template <class Work>
  static void forEachRowBand(int rows, const Work& work) {
    const int bands = bandCount(rows);
    cv::parallel_for_(cv::Range(0, bands), [&](const cv::Range& range) {
      for (int band = range.start; band < range.end; ++band) {
        work(cv::Range(rows * band / bands, rows * (band + 1) / bands));
      }
    });
  }

  /// @brief Filters the spectrum with one scale and transforms both responses back
  void respond(const detail::FrequencyScale& scale) {
    const auto inverse = [this](cv::Mat& response) {
      parallelDft(product_, response, buffers_, cv::DFT_INVERSE | cv::DFT_SCALE);
    };
    product_.create(bank_.dft, CV_32FC2);
    forEachRowBand(bank_.dft.height, [&](const cv::Range& rows) {
      for (int y = rows.start; y != rows.end; ++y) {
        const auto* in = spectrum_.ptr<cv::Vec2f>(y);
        const auto* filter = scale.even.ptr<float>(y);
        auto* out = product_.ptr<cv::Vec2f>(y);
        for (int x = 0; x != bank_.dft.width; ++x) out[x] = in[x] * filter[x];
      }
    });
    inverse(even_response_);
    forEachRowBand(bank_.dft.height, [&](const cv::Range& rows) {
      cv::Mat out = product_.rowRange(rows);
      cv::mulSpectrums(spectrum_.rowRange(rows), scale.odd.rowRange(rows), out, cv::DFT_ROWS);
    });
    inverse(odd_response_);
  }

  /// @brief Adds the responses of one scale to the sums, or starts the sums with them
  void accumulate(bool first) {
    for (cv::Mat* image : {&even_, &ox_, &oy_, &magnitude_}) image->create(bank_.image, CV_32F);
    if (bank_.congruency) {
      sum_amplitude_.create(bank_.image, CV_32F);
      max_amplitude_.create(bank_.image, CV_32F);
    }
    const int x_channel = bank_.swap_odd ? 1 : 0;
    forEachRowBand(bank_.image.height, [&](const cv::Range& rows) {
      for (int y = rows.start; y != rows.end; ++y) {
        const auto* even_in = even_response_.ptr<cv::Vec2f>(y);
        const auto* odd_in = odd_response_.ptr<cv::Vec2f>(y);
        auto* even = even_.ptr<float>(y);
        auto* ox = ox_.ptr<float>(y);
        auto* oy = oy_.ptr<float>(y);
        for (int x = 0; x != bank_.image.width; ++x) {
          const float e = even_in[x][0];
          const float dx = odd_in[x][x_channel];
          const float dy = odd_in[x][1 - x_channel];
          even[x] = first ? e : even[x] + e;
          ox[x] = first ? dx : ox[x] + dx;
          oy[x] = first ? dy : oy[x] + dy;
        }
        if (!bank_.congruency) continue;
        auto* sum = sum_amplitude_.ptr<float>(y);
        auto* maximum = max_amplitude_.ptr<float>(y);
        for (int x = 0; x != bank_.image.width; ++x) {
          const float e = even_in[x][0];
          const float amplitude = std::sqrt(e * e + odd_in[x].dot(odd_in[x]));
          sum[x] = first ? amplitude : sum[x] + amplitude;
          maximum[x] = first ? amplitude : std::max(maximum[x], amplitude);
        }
      }
    });
  }

  /// @brief Computes the magnitude from the sums
  void combine(float threshold) {
    forEachRowBand(bank_.image.height, [&](const cv::Range& rows) {
      cv::Mat magnitude = magnitude_.rowRange(rows);
      cv::magnitude(ox_.rowRange(rows), oy_.rowRange(rows), magnitude);
      if (!bank_.congruency) return;

      const detail::PhaseCongruencyParameters& p = *bank_.congruency;
      const float eps = detail::kPhaseCongruencyEpsilon;
      cv::magnitude(magnitude, even_.rowRange(rows), magnitude);
      const cv::Mat sum = sum_amplitude_.rowRange(rows);
      cv::Mat spread;
      cv::divide(sum, max_amplitude_.rowRange(rows) + eps, spread);
      const double slope = -p.gain / static_cast<double>(bank_.scales.size() - 1);
      spread.convertTo(spread, CV_32F, slope, p.cut_off * p.gain - slope);
      cv::exp(spread, spread);
      for (int y = 0; y != magnitude.rows; ++y) {
        auto* out = magnitude.ptr<float>(y);
        const auto* amplitude = sum.ptr<float>(y);
        const auto* penalty = spread.ptr<float>(y);
        for (int x = 0; x != magnitude.cols; ++x) {
          const float energy = out[x];
          const float excess = energy - threshold;
          if (excess <= 0) {
            out[x] = 0;
            continue;
          }
          const float deviation = std::acos(std::min(1.0F, energy / (amplitude[x] + eps)));
          out[x] =
              std::max(0.0F, 1.0F - p.deviation_gain * deviation) * excess / ((energy + eps) * (1.0F + penalty[x]));
        }
      }
    });
  }

  detail::FrequencyBank bank_;
  DftBuffers buffers_{};
  cv::Mat padded_{};
  cv::Mat complex_{};
  cv::Mat spectrum_{};
  cv::Mat product_{};
  cv::Mat even_response_{};
  cv::Mat odd_response_{};
  cv::Mat even_{};
  cv::Mat ox_{};
  cv::Mat oy_{};
  cv::Mat sum_amplitude_{};
  cv::Mat max_amplitude_{};
  cv::Mat magnitude_{};
};

}  // namespace lsfm::perf
