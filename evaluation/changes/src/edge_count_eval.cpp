/// @file edge_count_eval.cpp
/// @brief Edge pixels of the zero crossings and of Sobel filters of several sizes on one image.
///
/// Usage: edge_count_eval <image>

#include <edge/nms.hpp>
#include <edge/zc.hpp>
#include <imgproc/derivative_gradient.hpp>
#include <imgproc/laplace.hpp>
#include <opencv2/imgcodecs.hpp>

#include <cstdio>

namespace {

int edge_pixels(const cv::Mat& direction_map) { return cv::countNonZero(direction_map >= 0); }

template <class Laplace, class LT>
void zero_crossings(const char* name, const cv::Mat& image) {
  Laplace laplace;
  laplace.process(image);
  lsfm::ZeroCrossing<LT, LT, float, lsfm::FastZC<LT, LT, float>> zc;
  // the threshold is the same share of the range of every response
  const auto threshold = static_cast<LT>(0.008 * static_cast<double>(laplace.laplaceRange().upper));
  zc.process(laplace.laplace(), threshold, threshold);
  std::printf("%-32s %d\n", name, edge_pixels(zc.directionMap()));
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::fprintf(stderr, "usage: %s <image>\n", argv[0]);
    return 1;
  }
  const cv::Mat image = cv::imread(argv[1], cv::IMREAD_GRAYSCALE);
  if (image.empty()) {
    std::fprintf(stderr, "cannot read %s\n", argv[1]);
    return 1;
  }

  zero_crossings<lsfm::LaplaceSimple<uchar, short>, short>("LaplaceSimple<uchar, short>", image);
  zero_crossings<lsfm::LaplaceSimple<uchar, float>, float>("LaplaceSimple<uchar, float>", image);
  zero_crossings<lsfm::LoG<uchar, float>, float>("LoG<uchar, float>", image);

  for (const int taps : {3, 5, 7, 11}) {
    lsfm::DerivativeGradient<uchar, short, int, float> gradient;
    gradient.value("grad_kernel_size", taps);
    gradient.process(image);
    lsfm::NonMaximaSuppression<short, int, float> nms(0.004, 0.012);
    nms.process(gradient);
    std::printf("Sobel of %2d taps                 %d\n", taps, edge_pixels(nms.directionMap()));
  }
  return 0;
}
