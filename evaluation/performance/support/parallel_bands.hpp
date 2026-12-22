/// @file parallel_bands.hpp
/// @brief Multi-threaded CPU baselines for the GPU benchmark: a filter applied
/// in horizontal bands, a 2D FFT with its passes spread over threads, and a
/// scope that pins OpenCV to one thread

#pragma once

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cstddef>
#include <vector>

namespace lsfm::perf {

/// @brief Pins OpenCV to one thread while it lives and restores the earlier
/// thread count when it ends
class SingleThreadScope {
 public:
  /// @brief Saves OpenCV's thread count and sets it to 1
  SingleThreadScope() : previous_(cv::getNumThreads()) { cv::setNumThreads(1); }
  /// @brief Restores the thread count saved on construction
  ~SingleThreadScope() { cv::setNumThreads(previous_); }

  SingleThreadScope(const SingleThreadScope&) = delete;
  SingleThreadScope& operator=(const SingleThreadScope&) = delete;
  SingleThreadScope(SingleThreadScope&&) = delete;
  SingleThreadScope& operator=(SingleThreadScope&&) = delete;

 private:
  int previous_{1};
};

/// @brief The number of horizontal bands an image is split into: one per
/// OpenCV thread, and never more than its rows
/// @param rows The image's row count
/// @return The band count, at least 1
inline int bandCount(int rows) { return std::max(1, std::min(rows, cv::getNumThreads())); }

/// @brief The per-band images a banded filter keeps between calls, so a timed
/// run reuses them instead of allocating each band's output again
struct BandBuffers {
  /// @brief One filtered band, with its overlap rows, per band
  std::vector<cv::Mat> filtered{};
};

/// @brief Applies a row-local filter to an image in horizontal bands, in
/// parallel, writing each band's rows of the preallocated destination
///
/// With a radius of 0 each band is filtered in place, as a region of the
/// source and the destination. Otherwise each band is filtered as the region
/// of the source with `radius` rows above and below it, as far as the image
/// reaches, into its buffer, and only its own rows are copied out: the extra
/// rows give the filter the neighbors the whole-image call sees, so the image's
/// own edges are its only border. The filter must treat the region as an image
/// of its own (cv::BORDER_ISOLATED): OpenCV filters a region that borrows its
/// neighbors on another code path than a whole image, and cv::GaussianBlur's
/// fixed-point 8-bit path, for one, is taken only for an isolated region or a
/// whole image, so only an isolated region keeps the result bit for bit equal.
/// @param src The source image
/// @param dst The destination, allocated to the source's size
/// @param radius The rows a band needs above and below it: the kernel radius
/// @param buffers The per-band images, reused between calls
/// @param filter Called as filter(source band, destination band)
template <class Filter>
void forEachBand(const cv::Mat& src, cv::Mat& dst, int radius, BandBuffers& buffers, const Filter& filter) {
  CV_Assert(src.rows == dst.rows && src.cols == dst.cols && radius >= 0);
  const int bands = bandCount(src.rows);
  buffers.filtered.resize(static_cast<std::size_t>(bands));
  cv::parallel_for_(cv::Range(0, bands), [&](const cv::Range& range) {
    for (int band = range.start; band < range.end; ++band) {
      const int first = src.rows * band / bands;
      const int last = src.rows * (band + 1) / bands;
      cv::Mat out = dst.rowRange(first, last);
      if (radius == 0) {
        filter(src.rowRange(first, last), out);
        continue;
      }
      const int top = std::max(0, first - radius);
      const int bottom = std::min(src.rows, last + radius);
      cv::Mat& filtered = buffers.filtered[static_cast<std::size_t>(band)];
      filter(src.rowRange(top, bottom), filtered);
      filtered.rowRange(first - top, last - top).copyTo(out);
    }
  });
}

/// @brief cv::GaussianBlur in parallel horizontal bands
/// @param src The source image
/// @param dst The blurred image, of the source's size and type
/// @param ksize The kernel size, odd and positive in both directions
/// @param sigma The kernel's sigma in x and y, 0 to derive it from ksize
/// @param buffers The per-band images, reused between calls
inline void bandedGaussianBlur(const cv::Mat& src, cv::Mat& dst, cv::Size ksize, double sigma, BandBuffers& buffers) {
  CV_Assert(ksize.width > 0 && ksize.height > 0 && ksize.width % 2 == 1 && ksize.height % 2 == 1);
  dst.create(src.size(), src.type());
  forEachBand(src, dst, ksize.height / 2, buffers, [&](const cv::Mat& in, cv::Mat& out) {
    cv::GaussianBlur(in, out, ksize, sigma, sigma, cv::BORDER_DEFAULT | cv::BORDER_ISOLATED);
  });
}

/// @brief The x and y derivatives of cv::Sobel in parallel horizontal bands
/// @param src The source image
/// @param dx The x derivative
/// @param dy The y derivative
/// @param ddepth The derivatives' depth
/// @param ksize The Sobel kernel size: 3, 5 or 7, whose radius is ksize / 2
/// @param buffers The per-band images, reused between calls
inline void bandedSobel(const cv::Mat& src, cv::Mat& dx, cv::Mat& dy, int ddepth, int ksize, BandBuffers& buffers) {
  CV_Assert(ksize == 3 || ksize == 5 || ksize == 7);
  dx.create(src.size(), CV_MAKETYPE(ddepth, src.channels()));
  dy.create(src.size(), CV_MAKETYPE(ddepth, src.channels()));
  const int radius = ksize / 2;
  const int border = cv::BORDER_DEFAULT | cv::BORDER_ISOLATED;
  forEachBand(src, dx, radius, buffers,
              [&](const cv::Mat& in, cv::Mat& out) { cv::Sobel(in, out, ddepth, 1, 0, ksize, 1, 0, border); });
  forEachBand(src, dy, radius, buffers,
              [&](const cv::Mat& in, cv::Mat& out) { cv::Sobel(in, out, ddepth, 0, 1, ksize, 1, 0, border); });
}

/// @brief The intermediate spectra parallelDft keeps between calls, so a timed
/// run reuses them instead of allocating three full frames again
struct DftBuffers {
  /// @brief The row pass's result
  cv::Mat rows{};
  /// @brief The row pass's result, transposed
  cv::Mat transposed{};
  /// @brief The column pass's result, transposed
  cv::Mat columns{};
  /// @brief The row passes' bands, which need no buffer of their own
  BandBuffers bands{};
};

/// @brief The 2D DFT of a complex 32-bit float image with its row pass and its
/// column pass each spread over threads
///
/// The row pass transforms bands of rows with cv::DFT_ROWS; the result is
/// transposed, so the column pass is a row pass too, and transposed back.
/// @param src A CV_32FC2 image
/// @param dst Its complex spectrum, as cv::dft(src, dst, cv::DFT_COMPLEX_OUTPUT)
/// @param buffers The intermediate spectra, reused between calls
/// @param flags 0, or cv::DFT_INVERSE | cv::DFT_SCALE for the inverse transform
inline void parallelDft(const cv::Mat& src, cv::Mat& dst, DftBuffers& buffers, int flags = 0) {
  CV_Assert(src.type() == CV_32FC2);
  const auto rowPass = [&buffers, flags](const cv::Mat& in, cv::Mat& out) {
    out.create(in.size(), in.type());
    forEachBand(in, out, 0, buffers.bands, [flags](const cv::Mat& band, cv::Mat& result) {
      cv::dft(band, result, flags | cv::DFT_ROWS | cv::DFT_COMPLEX_OUTPUT);
    });
  };
  rowPass(src, buffers.rows);
  cv::transpose(buffers.rows, buffers.transposed);
  rowPass(buffers.transposed, buffers.columns);
  cv::transpose(buffers.columns, dst);
}

}  // namespace lsfm::perf
