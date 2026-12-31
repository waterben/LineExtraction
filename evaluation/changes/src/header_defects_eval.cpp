/// @file header_defects_eval.cpp
/// @brief Sub-pixel offsets from integer magnitudes, and two ways of non-local means denoising of color photos.
///
/// Usage: header_defects_eval [<folder of color photos>]
///
/// The step edges of the first measure are made by the program. Without a folder it stops after them.

#include <edge/spe.hpp>
#include <imgproc/derivative_gradient.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/opencv_modules.hpp>
#ifdef HAVE_OPENCV_PHOTO
#  include <opencv2/photo.hpp>
#endif

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

constexpr int kSize = 33;

/// A vertical step edge at column position x0, each pixel as bright as the share of it beyond the edge.
cv::Mat step_edge(double x0) {
  cv::Mat image(kSize, kSize, CV_8U);
  for (int col = 0; col != kSize; ++col) {
    const double share = std::min(1.0, std::max(0.0, col + 0.5 - x0));
    image.col(col).setTo(cv::saturate_cast<uchar>(50.0 + 150.0 * share));
  }
  cv::GaussianBlur(image, image, cv::Size(5, 5), 1.0);
  return image;
}

/// Mean distance of the estimated edge from the true one over 99 positions between two pixel borders.
template <template <class, class> class Estimator>
double mean_offset_error() {
  using SPE = lsfm::SubPixelEstimator<float, int, cv::Point_, Estimator>;
  double sum = 0;
  int count = 0;
  for (int k = -49; k <= 49; ++k) {
    const double x0 = 16.0 + k / 100.0;
    lsfm::DerivativeGradient<uchar, short, int, float> gradient;
    gradient.process(step_edge(x0));
    const cv::Mat magnitude = gradient.magnitude();
    const int row = kSize / 2;
    int peak = 1;
    for (int col = 2; col != kSize - 1; ++col)
      if (magnitude.at<int>(row, col) > magnitude.at<int>(row, peak)) peak = col;
    cv::Point_<float> point;
    SPE::estimate(cv::Point(peak, row), cv::Point(1, 0), magnitude, point);
    sum += std::abs(point.x - x0);
    ++count;
  }
  return sum / count;
}

#ifdef HAVE_OPENCV_PHOTO
/// Mean PSNR of the photos after Gaussian noise of sigma and non-local means of strength h, the channels filtered
/// together and as brightness and color.
void denoise(const std::vector<cv::Mat>& photos, double sigma, double factor) {
  const float h = static_cast<float>(sigma * factor);
  cv::RNG rng(7);
  double noisy_sum = 0, together = 0, split = 0;
  for (const cv::Mat& clean : photos) {
    cv::Mat noise(clean.size(), CV_32FC3), sum, noisy, denoised;
    rng.fill(noise, cv::RNG::NORMAL, 0.0, sigma);
    clean.convertTo(sum, CV_32FC3);
    sum += noise;
    sum.convertTo(noisy, CV_8UC3);
    noisy_sum += cv::PSNR(clean, noisy);
    cv::fastNlMeansDenoising(noisy, denoised, h, 7, 21);
    together += cv::PSNR(clean, denoised);
    cv::fastNlMeansDenoisingColored(noisy, denoised, h, h, 7, 21);
    split += cv::PSNR(clean, denoised);
  }
  const auto count = static_cast<double>(photos.size());
  std::printf("noise %2.0f, h %5.2f: noisy %.2f dB, together %.2f dB, brightness and color %.2f dB\n", sigma, h,
              noisy_sum / count, together / count, split / count);
}

/// Every tenth image of the folder, in the order of the names.
std::vector<cv::Mat> photos_of(const std::string& folder) {
  std::vector<cv::String> files;
  cv::glob(folder + "/*", files);
  std::sort(files.begin(), files.end());
  std::vector<cv::Mat> photos;
  for (std::size_t i = 0; i < files.size(); i += 10) {
    cv::Mat photo = cv::imread(files[i], cv::IMREAD_COLOR);
    if (!photo.empty()) photos.push_back(photo);
  }
  return photos;
}
#endif

}  // namespace

int main(int argc, char** argv) {
  std::printf("mean offset error, QuadraticEstimate: %.3f px\n", mean_offset_error<lsfm::QuadraticEstimate>());
  std::printf("mean offset error, SobelEstimate:     %.3f px\n", mean_offset_error<lsfm::SobelEstimate>());
  if (argc != 2) return 0;
#ifdef HAVE_OPENCV_PHOTO
  const std::vector<cv::Mat> photos = photos_of(argv[1]);
  if (photos.empty()) {
    std::fprintf(stderr, "no image in %s\n", argv[1]);
    return 1;
  }
  std::printf("%zu photos\n", photos.size());
  for (const double sigma : {10.0, 20.0, 30.0})
    for (const double factor : {0.3, 0.5, 0.75, 1.0, 1.5}) denoise(photos, sigma, factor);
#endif
  return 0;
}
