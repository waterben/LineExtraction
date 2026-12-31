//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file image_operator.hpp
/// @brief Image preprocessing operators for pipeline-based processing.
///
/// This file provides a framework for composable image operations including
/// geometric transforms (rotation, scaling, translation), filtering (blur,
/// Gaussian, bilateral, median), and noise generation. Operators can be
/// chained into processing pipelines.

#pragma once

#include <opencv2/core/core.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#ifdef HAVE_OPENCV_PHOTO
#  include <opencv2/photo/photo.hpp>
#endif

#include <memory>
#include <string>

namespace lsfm {

/// @brief Abstract base class for image processing operators.
///
/// Provides a common interface for image transformation operations that
/// can be applied in-place or with separate input/output images. Operators
/// can be composed into pipelines using PipelineOperator.
class ImageOperator {
  std::string name_;                    ///< @brief Operator name for identification.
  ImageOperator(const ImageOperator&);  ///< Deleted copy constructor.

 public:
  virtual ~ImageOperator() {}

  /// @brief Get the operator name.
  /// @return Name string identifying the operator type.
  inline std::string name() const { return name_; }

  /// @brief Apply the operator to an image in-place.
  /// @param[in,out] img Image to transform.
  virtual void apply(cv::Mat& img) = 0;

  /// @brief Apply the operator with separate input/output images.
  /// @param[in] in Input image.
  /// @param[out] out Output image (copy of input with transformation applied).
  inline void apply(const cv::Mat& in, cv::Mat& out) {
    in.copyTo(out);
    apply(out);
  }

  /// @brief Apply the operator to an image in-place, same as apply().
  /// @param[in,out] img Image to transform.
  inline void operator()(cv::Mat& img) { this->apply(img); }

  /// @brief Copy the input into the output and apply the operator to the output.
  /// @param[in] in Input image.
  /// @param[out] out Output image.
  inline void operator()(const cv::Mat& in, cv::Mat& out) {
    in.copyTo(out);
    apply(out);
  }

 protected:
  /// @brief Construct an operator with a name.
  /// @param[in] n Operator name string.
  ImageOperator(const std::string& n) : name_(n) {}
};

/// @brief Shared pointer to an image operator.
typedef std::shared_ptr<ImageOperator> ImageOperatorPtr;
/// @brief List of shared image operator pointers.
typedef std::vector<ImageOperatorPtr> ImageOperatorPtrVec;


/// @brief Operator pipeline for chaining multiple image operations.
///
/// Allows building a sequence of image operators that are applied
/// in order to an input image.
class PipelineOperator : public ImageOperator {
 public:
  std::vector<ImageOperatorPtr> pipePtr;  ///< @brief Owners parallel to pipe; empty for operators pushed raw.
  std::vector<ImageOperator*> pipe;       ///< @brief Operators in the order apply() runs them.

  /// @brief Construct an empty pipeline.
  PipelineOperator() : ImageOperator("Pipeline"), pipePtr{}, pipe{} {}
  virtual ~PipelineOperator() {}

  /// @brief Add an operator the pipeline keeps alive.
  /// @param[in] op Shared pointer to operator (the pipeline shares ownership).
  void push(const ImageOperatorPtr& op) {
    pipePtr.push_back(op);
    pipe.push_back(op.get());
  }

  /// @brief Add a non-owned operator to the pipeline.
  /// @param[in] op Raw pointer to operator (caller retains ownership).
  void push(ImageOperator* op) {
    pipePtr.push_back(ImageOperatorPtr());
    pipe.push_back(op);
  }

  /// @brief Remove the last operator from the pipeline.
  void pop() {
    pipe.pop_back();
    pipePtr.pop_back();
  }

  /// @brief Clear all operators from the pipeline.
  void clear() {
    pipe.clear();
    pipePtr.clear();
  }

  /// @brief Apply all operators in sequence.
  /// @param[in,out] img Image to process through the pipeline.
  virtual void apply(cv::Mat& img) {
    for_each(pipe.begin(), pipe.end(), [&img](ImageOperator* op) { op->apply(img); });
  }

  using ImageOperator::apply;
  using ImageOperator::name;

  /// @brief Create an empty pipeline behind a shared pointer.
  /// @return Shared pointer to the new pipeline.
  static ImageOperatorPtr create() { return ImageOperatorPtr(new PipelineOperator()); }
};

/// @brief Rotate an image around a pivot point.
/// @tparam T Numeric type for angle and coordinates (e.g., float, double).
template <class T>
class RotateOperator : public ImageOperator {
  T angle_;              ///< @brief Rotation angle in radians.
  cv::Point_<T> pivot_;  ///< @brief Center of rotation.
  int interp_;           ///< @brief Interpolation method.

 public:
  /// @brief Construct a rotation operator.
  /// @param[in] a Rotation angle in radians.
  /// @param[in] p Pivot point (center of rotation, default: origin).
  /// @param[in] i Interpolation method (default: cv::INTER_LINEAR).
  RotateOperator(T a, const cv::Point_<T>& p = cv::Point_<T>(0, 0), int i = cv::INTER_LINEAR)
      : ImageOperator("Rotate"), angle_(a), pivot_(p), interp_(i) {}
  virtual ~RotateOperator() {}

  /// @brief Rotate the image by the angle around the pivot, keeping its size.
  ///
  /// A positive angle turns the image counter-clockwise on screen. Pixels that map from outside the source
  /// repeat the nearest border pixel.
  /// @param[in,out] img Image to rotate.
  virtual void apply(cv::Mat& img) {
    T a = cos(angle_), b = sin(angle_), _1 = 1;
    cv::Mat tmp;
    // rotate image
    cv::Matx<T, 2, 3> m(a, b, (_1 - a) * pivot_.x - b * pivot_.y, -b, a, b * pivot_.x + (_1 - a) * pivot_.y);
    cv::warpAffine(img, tmp, m, img.size(), interp_, cv::BORDER_REPLICATE);
    img = tmp;
  }

  using ImageOperator::apply;
  using ImageOperator::name;

  /// @brief Create the operator behind a shared pointer.
  /// @param a Rotation angle in radians.
  /// @param p Pivot point in pixels (default: origin).
  /// @param i OpenCV interpolation flag (default: cv::INTER_LINEAR).
  /// @return Shared pointer to the new operator.
  static ImageOperatorPtr create(T a, const cv::Point_<T>& p = cv::Point_<T>(0, 0), int i = cv::INTER_LINEAR) {
    return ImageOperatorPtr(new RotateOperator(a, p, i));
  }
};

/// @brief Scale an image around a pivot point.
/// @tparam T Numeric type for scale factors and coordinates.
template <class T>
class ScaleOperator : public ImageOperator {
  cv::Point_<T> scale_;  ///< @brief Scale factors (x, y).
  cv::Point_<T> pivot_;  ///< @brief Center of scaling.
  int interp_;           ///< @brief Interpolation method.

 public:
  /// @brief Construct with separate X/Y scale factors.
  /// @param[in] s Scale factors as (sx, sy).
  /// @param[in] p Pivot point (default: origin).
  /// @param[in] i Interpolation method (default: cv::INTER_LINEAR).
  ScaleOperator(const cv::Point_<T>& s, const cv::Point_<T>& p = cv::Point_<T>(0, 0), int i = cv::INTER_LINEAR)
      : ImageOperator("Scale"), scale_(s), pivot_(p), interp_(i) {}

  /// @brief Construct with uniform scale factor.
  /// @param[in] s Uniform scale factor.
  /// @param[in] p Pivot point (default: origin).
  /// @param[in] i Interpolation method (default: cv::INTER_LINEAR).
  ScaleOperator(T s, const cv::Point_<T>& p = cv::Point_<T>(0, 0), int i = cv::INTER_LINEAR)
      : ImageOperator("Scale"), scale_(s, s), pivot_(p), interp_(i) {}
  virtual ~ScaleOperator() {}

  /// @brief Scale the image around the pivot, keeping its size.
  ///
  /// Pixels that map from outside the source are set to zero.
  /// @param[in,out] img Image to scale.
  virtual void apply(cv::Mat& img) {
    cv::Mat tmp;
    // scale image
    cv::Matx<T, 2, 3> m(scale_.x, 0, (1 - scale_.x) * pivot_.x, 0, scale_.y, (1 - scale_.y) * pivot_.y);
    cv::warpAffine(img, tmp, m, img.size(), interp_);
    img = tmp;
  }


  using ImageOperator::apply;
  using ImageOperator::name;
  /// @brief Create the operator behind a shared pointer.
  /// @param s Scale factors as (sx, sy).
  /// @param p Pivot point in pixels (default: origin).
  /// @param i OpenCV interpolation flag (default: cv::INTER_LINEAR).
  /// @return Shared pointer to the new operator.
  static ImageOperatorPtr create(const cv::Point_<T>& s,
                                 const cv::Point_<T>& p = cv::Point_<T>(0, 0),
                                 int i = cv::INTER_LINEAR) {
    return ImageOperatorPtr(new ScaleOperator(s, p, i));
  }

  /// @brief Create the operator behind a shared pointer.
  /// @param s Scale factor for both axes.
  /// @param p Pivot point in pixels (default: origin).
  /// @param i OpenCV interpolation flag (default: cv::INTER_LINEAR).
  /// @return Shared pointer to the new operator.
  static ImageOperatorPtr create(T s, const cv::Point_<T>& p = cv::Point_<T>(0, 0), int i = cv::INTER_LINEAR) {
    return ImageOperatorPtr(new ScaleOperator(s, p, i));
  }
};

/// @brief Translate (shift) an image by a fixed offset.
/// @tparam T Numeric type for translation coordinates.
template <class T>
class TranslateOperator : public ImageOperator {
  cv::Point_<T> trans_;  ///< @brief Translation offset (dx, dy).
  int interp_;           ///< @brief Interpolation method.

 public:
  /// @brief Construct a translation operator.
  /// @param[in] t Translation offset as (dx, dy).
  /// @param[in] i Interpolation method (default: cv::INTER_LINEAR).
  TranslateOperator(const cv::Point_<T>& t, int i = cv::INTER_LINEAR)
      : ImageOperator("Translate"), trans_(t), interp_(i) {}
  virtual ~TranslateOperator() {}

  /// @brief Shift the image by the offset, keeping its size.
  ///
  /// Pixels that map from outside the source are set to zero.
  /// @param[in,out] img Image to shift.
  virtual void apply(cv::Mat& img) {
    cv::Mat tmp;
    // translate image
    cv::Matx<T, 2, 3> m(1, 0, trans_.x, 0, 1, trans_.y);
    cv::warpAffine(img, tmp, m, img.size(), interp_);
    img = tmp;
  }

  using ImageOperator::apply;
  using ImageOperator::name;

  /// @brief Create the operator behind a shared pointer.
  /// @param t Translation offset as (dx, dy) in pixels.
  /// @param i OpenCV interpolation flag (default: cv::INTER_LINEAR).
  /// @return Shared pointer to the new operator.
  static ImageOperatorPtr create(const cv::Point_<T>& t, int i = cv::INTER_LINEAR) {
    return ImageOperatorPtr(new TranslateOperator(t, i));
  }
};

/// @brief Apply an affine transformation to an image.
/// @tparam T Numeric type for transformation matrix elements.
template <class T>
class AffineOperator : public ImageOperator {
  cv::Matx<T, 2, 3> map_;  ///< @brief 2x3 affine transformation matrix.
  int interp_;             ///< @brief Interpolation method.

 public:
  /// @brief Construct an affine transformation operator.
  /// @param[in] m 2x3 affine transformation matrix.
  /// @param[in] i Interpolation method (default: cv::INTER_LINEAR).
  AffineOperator(const cv::Matx<T, 2, 3>& m, int i = cv::INTER_LINEAR) : ImageOperator("Affine"), map_(m), interp_(i) {}
  virtual ~AffineOperator() {}

  /// @brief Warp the image with the affine matrix, keeping its size.
  /// @param[in,out] img Image to warp.
  virtual void apply(cv::Mat& img) {
    cv::Mat tmp;
    // warpAffine image
    cv::warpAffine(img, tmp, map_, img.size(), interp_);
    img = tmp;
  }

  using ImageOperator::apply;
  using ImageOperator::name;

  /// @brief Create the operator behind a shared pointer.
  /// @param m 2x3 matrix mapping source to destination coordinates.
  /// @param i OpenCV interpolation flag (default: cv::INTER_LINEAR).
  /// @return Shared pointer to the new operator.
  static ImageOperatorPtr create(const cv::Matx<T, 2, 3>& m, int i = cv::INTER_LINEAR) {
    return ImageOperatorPtr(new AffineOperator(m, i));
  }
};

/// @brief Apply a perspective transformation to an image.
/// @tparam T Numeric type for transformation matrix elements.
template <class T>
class PerspectiveOperator : public ImageOperator {
  cv::Matx<T, 3, 3> map_;  ///< @brief 3x3 perspective transformation matrix.
  int interp_;             ///< @brief Interpolation method.

 public:
  /// @brief Construct a perspective transformation operator.
  /// @param[in] m 3x3 perspective (homography) matrix.
  /// @param[in] i Interpolation method (default: cv::INTER_LINEAR).
  PerspectiveOperator(const cv::Matx<T, 3, 3>& m, int i = cv::INTER_LINEAR)
      : ImageOperator("Perspective"), map_(m), interp_(i) {}
  virtual ~PerspectiveOperator() {}

  /// @brief Warp the image with the homography, keeping its size.
  /// @param[in,out] img Image to warp.
  virtual void apply(cv::Mat& img) {
    cv::Mat tmp;
    // warpPerspective image
    cv::warpPerspective(img, tmp, map_, img.size(), interp_);
    img = tmp;
  }

  using ImageOperator::apply;
  using ImageOperator::name;

  /// @brief Create the operator behind a shared pointer.
  /// @param m 3x3 homography mapping source to destination coordinates.
  /// @param i OpenCV interpolation flag (default: cv::INTER_LINEAR).
  /// @return Shared pointer to the new operator.
  static ImageOperatorPtr create(const cv::Matx<T, 3, 3>& m, int i = cv::INTER_LINEAR) {
    return ImageOperatorPtr(new PerspectiveOperator(m, i));
  }
};

/// @brief No-operation placeholder operator.
///
/// Passes through images unchanged. Useful as a placeholder in pipelines.
class NoOp : public ImageOperator {
 public:
  /// @brief Construct a no-op operator.
  NoOp() : ImageOperator("Noop") {}
  virtual ~NoOp() {}

  /// @brief Does nothing to the image.
  virtual void apply(cv::Mat& /*img*/) {}

  using ImageOperator::apply;
  using ImageOperator::name;

  /// @brief Create a no-op operator behind a shared pointer.
  /// @return Shared pointer to the new operator.
  static ImageOperatorPtr create() { return ImageOperatorPtr(new NoOp); }
};

/// @brief Resize an image to specified dimensions.
class ResizeOperator : public ImageOperator {
  int width_;   ///< @brief Target width.
  int height_;  ///< @brief Target height.
  int interp_;  ///< @brief Interpolation method.

 public:
  /// @brief Construct a resize operator.
  /// @param[in] w Target width in pixels.
  /// @param[in] h Target height in pixels.
  /// @param[in] i Interpolation method (default: cv::INTER_LINEAR).
  ResizeOperator(int w, int h, int i = cv::INTER_LINEAR) : ImageOperator("Resize"), width_(w), height_(h), interp_(i) {}
  virtual ~ResizeOperator() {}

  /// @brief Resize the image to the target width and height.
  /// @param[in,out] img Image to resize.
  virtual void apply(cv::Mat& img) {
    cv::Mat tmp;
    // resize image
    cv::resize(img, tmp, cv::Size(width_, height_), 0, 0, interp_);
    img = tmp;
  }

  using ImageOperator::apply;
  using ImageOperator::name;

  /// @brief Create the operator behind a shared pointer.
  /// @param w Target width in pixels.
  /// @param h Target height in pixels.
  /// @param i OpenCV interpolation flag (default: cv::INTER_LINEAR).
  /// @return Shared pointer to the new operator.
  static ImageOperatorPtr create(int w, int h, int i = cv::INTER_LINEAR) {
    return ImageOperatorPtr(new ResizeOperator(w, h, i));
  }
};

/// @brief Apply box blur (uniform averaging) filter.
class BlurOperator : public ImageOperator {
  int blur_;  ///< @brief Kernel size for blur.

 public:
  /// @brief Construct a blur operator.
  /// @param[in] b Kernel size (blur x blur).
  BlurOperator(int b) : ImageOperator("Blur"), blur_(b) {}
  virtual ~BlurOperator() {}

  /// @brief Smooth the image with a normalized box filter.
  /// @param[in,out] img Image to blur.
  virtual void apply(cv::Mat& img) {
    // blur image
    cv::blur(img, img, cv::Size(blur_, blur_));
  }

  using ImageOperator::apply;
  using ImageOperator::name;

  /// @brief Create the operator behind a shared pointer.
  /// @param b Side length of the square kernel in pixels.
  /// @return Shared pointer to the new operator.
  static ImageOperatorPtr create(int b) { return ImageOperatorPtr(new BlurOperator(b)); }
};

/// @brief Apply Gaussian blur filter.
class GaussianBlurOperator : public ImageOperator {
  double sigma_;    ///< @brief Gaussian sigma (standard deviation).
  cv::Size ksize_;  ///< @brief Kernel size (computed from sigma if zero).

 public:
  /// @brief Construct with sigma and optional kernel size.
  /// @param[in] s Gaussian sigma.
  /// @param[in] ks Kernel size (if zero, computed from sigma).
  GaussianBlurOperator(double s, const cv::Size& ks = cv::Size(0, 0))
      : ImageOperator("GaussionBlur"), sigma_(s), ksize_(ks) {}

  /// @brief Construct with explicit kernel size.
  /// @param[in] b Kernel size (sigma computed automatically).
  GaussianBlurOperator(int b) : ImageOperator("GaussionBlur"), sigma_(0), ksize_(b, b) {}
  virtual ~GaussianBlurOperator() {}

  /// @brief Smooth the image with a Gaussian filter.
  /// @param[in,out] img Image to blur.
  virtual void apply(cv::Mat& img) {
    // gaussian blur image
    cv::GaussianBlur(img, img, ksize_, sigma_);
  }

  using ImageOperator::apply;
  using ImageOperator::name;

  /// @brief Create the operator behind a shared pointer.
  /// @param s Gaussian sigma.
  /// @param ks Kernel size; if (0, 0), OpenCV derives it from sigma.
  /// @return Shared pointer to the new operator.
  static ImageOperatorPtr create(double s, const cv::Size& ks = cv::Size(0, 0)) {
    return ImageOperatorPtr(new GaussianBlurOperator(s, ks));
  }
  /// @brief Create the operator behind a shared pointer.
  /// @param b Side length of the square kernel, odd; OpenCV derives sigma from it.
  /// @return Shared pointer to the new operator.
  static ImageOperatorPtr create(int b) { return ImageOperatorPtr(new GaussianBlurOperator(b)); }
};

/// @brief Apply median blur filter for noise reduction.
///
/// Median filtering is effective for salt-and-pepper noise removal
/// while preserving edges.
class MedianBlurOperator : public ImageOperator {
  int ksize_;  ///< @brief Kernel size (must be odd).

 public:
  /// @brief Construct a median blur operator.
  /// @param[in] ks Kernel size, must be odd (default: 3).
  MedianBlurOperator(int ks = 3) : ImageOperator("MedianBlur"), ksize_(ks) {}
  virtual ~MedianBlurOperator() {}

  /// @brief Replace every pixel with the median of its neighborhood.
  /// @param[in,out] img Image to filter.
  virtual void apply(cv::Mat& img) {
    // median blur image
    cv::medianBlur(img, img, ksize_);
  }

  using ImageOperator::apply;
  using ImageOperator::name;

  /// @brief Create the operator behind a shared pointer.
  /// @param ks Side length of the square neighborhood, odd (default: 3).
  /// @return Shared pointer to the new operator.
  static ImageOperatorPtr create(int ks = 3) { return ImageOperatorPtr(new MedianBlurOperator(ks)); }
};

/// @brief Apply bilateral filter for edge-preserving smoothing.
///
/// Bilateral filtering smooths images while keeping edges sharp by considering
/// both spatial distance and color similarity.
class BilateralOperator : public ImageOperator {
  double sCol_;    ///< @brief Filter sigma in color space.
  double sSpace_;  ///< @brief Filter sigma in coordinate space.
  int d_;          ///< @brief Diameter of pixel neighborhood.

 public:
  /// @brief Construct a bilateral filter operator.
  /// @param[in] d Diameter of neighborhood (if <= 0, computed from sigmaSpace).
  /// @param[in] sigmaColor Filter sigma in color space.
  /// @param[in] sigmaSpace Filter sigma in coordinate space.
  BilateralOperator(int d = 5, double sigmaColor = 50, double sigmaSpace = 50)
      : ImageOperator("BilateralFilter"), sCol_(sigmaColor), sSpace_(sigmaSpace), d_(d) {}
  virtual ~BilateralOperator() {}

  /// @brief Apply the bilateral filter to the image.
  /// @param[in,out] img Image to filter.
  virtual void apply(cv::Mat& img) {
    cv::Mat tmp;
    // Bilateral filter -> not inplace
    cv::bilateralFilter(img, tmp, d_, sCol_, sSpace_);
    img = tmp;
  }

  using ImageOperator::apply;
  using ImageOperator::name;

  /// @brief Create the operator behind a shared pointer.
  /// @param d Diameter of the pixel neighborhood; if <= 0, computed from sigmaSpace (default: 5).
  /// @param sigmaColor Filter sigma in color space (default: 50).
  /// @param sigmaSpace Filter sigma in coordinate space (default: 50).
  /// @return Shared pointer to the new operator.
  static ImageOperatorPtr create(int d = 5, double sigmaColor = 50, double sigmaSpace = 50) {
    return ImageOperatorPtr(new BilateralOperator(d, sigmaColor, sigmaSpace));
  }
};

#ifdef HAVE_OPENCV_PHOTO
/// @brief Apply Fast Non-Local Means Denoising filter.
///
/// Advanced denoising filter that searches for similar patches in the image
/// to perform averaging, providing excellent noise removal while preserving
/// texture and detail.
/// @note Requires OpenCV photo module (opencv_photo).
class FastNlMeansOperator : public ImageOperator {
  float h_;            ///< @brief Filter strength (higher h removes more noise).
  int tmpWinSize_;     ///< @brief Template window size (should be odd).
  int searchWinSize_;  ///< @brief Search window size (should be odd).

 public:
  /// @brief Construct a Fast NL Means denoising operator.
  /// @param[in] h Filter strength parameter (default: 3).
  /// @param[in] templateWindowSize Size of template patch (default: 7).
  /// @param[in] searchWindowSize Size of search area (default: 21).
  FastNlMeansOperator(float h = 3, int templateWindowSize = 7, int searchWindowSize = 21)
      : ImageOperator("FastNlMeansFilter"), h_(h), tmpWinSize_(templateWindowSize), searchWinSize_(searchWindowSize) {}
  virtual ~FastNlMeansOperator() {}

  /// @brief Denoise the image with non-local means.
  ///
  /// The channels of a color image are compared and averaged together. OpenCV's cv::fastNlMeansDenoisingColored,
  /// which splits brightness from color first, removed less noise at the same strength.
  /// @param[in,out] img Image to denoise.
  virtual void apply(cv::Mat& img) { cv::fastNlMeansDenoising(img, img, h_, tmpWinSize_, searchWinSize_); }

  using ImageOperator::apply;
  using ImageOperator::name;

  /// @brief Create the operator behind a shared pointer.
  /// @param h Filter strength (default: 3).
  /// @param templateWindowSize Side length of the template patch in pixels (default: 7).
  /// @param searchWindowSize Side length of the search window in pixels (default: 21).
  /// @return Shared pointer to the new operator.
  static ImageOperatorPtr create(float h = 3, int templateWindowSize = 7, int searchWindowSize = 21) {
    return ImageOperatorPtr(new FastNlMeansOperator(h, templateWindowSize, searchWindowSize));
  }
};
#endif  // HAVE_OPENCV_PHOTO


/// @brief Add uniform random noise to an image.
///
/// Adds noise sampled from a uniform distribution U[lower, upper] to each pixel.
class UniformNoiseOperator : public ImageOperator {
  double lower_;  ///< @brief Lower bound of uniform distribution.
  double upper_;  ///< @brief Upper bound of uniform distribution.

 public:
  /// @brief Construct a uniform noise operator.
  /// @param[in] l Lower bound of noise range.
  /// @param[in] u Upper bound of noise range.
  UniformNoiseOperator(double l, double u) : ImageOperator("UniformNoise"), lower_(l), upper_(u) {}
  virtual ~UniformNoiseOperator() {}

  /// @brief Add uniform noise to every pixel and channel.
  ///
  /// The sum is computed in double and converted back to the input depth, which saturates integer types.
  /// @param[in,out] img Image to add noise to.
  virtual void apply(cv::Mat& img) {
    cv::Mat noise(img.size(), CV_64F, cv::Scalar(0));
    int type = img.type();
    img.convertTo(img, CV_MAKETYPE(CV_64F, img.channels()));
    if (img.channels() > 1) {
      std::vector<cv::Mat> channels;
      cv::split(img, channels);
      for_each(channels.begin(), channels.end(), [&](cv::Mat& ch) {
        // uniform noise image
        cv::randu(noise, lower_, upper_);
        ch += noise;
      });
      cv::merge(channels, img);
    } else {
      cv::randu(noise, lower_, upper_);
      img += noise;
    }
    img.convertTo(img, type);
  }

  using ImageOperator::apply;
  using ImageOperator::name;

  /// @brief Create the operator.
  /// @param l Lower bound of the noise.
  /// @param u Upper bound of the noise.
  /// @return The operator.
  static ImageOperatorPtr create(double l, double u) { return ImageOperatorPtr(new UniformNoiseOperator(l, u)); }
};


/// @brief Add Gaussian random noise to an image.
///
/// Adds noise sampled from a Gaussian (normal) distribution N(mean, sigma²)
/// to each pixel. Commonly used for simulating sensor noise.
class GaussianNoiseOperator : public ImageOperator {
  double sigma_;  ///< @brief Standard deviation of Gaussian noise.
  double mean_;   ///< @brief Mean of Gaussian noise.

 public:
  /// @brief Construct a Gaussian noise operator.
  /// @param[in] s Standard deviation (sigma) of noise.
  /// @param[in] m Mean of noise distribution (default: 0).
  GaussianNoiseOperator(double s, double m = 0) : ImageOperator("GaussionNoise"), sigma_(s), mean_(m) {}
  virtual ~GaussianNoiseOperator() {}

  /// @brief Add the noise to an image.
  /// @param img [in,out] Image to add noise to.
  virtual void apply(cv::Mat& img) {
    cv::Mat noise(img.size(), CV_64F, cv::Scalar(0));
    int type = img.type();
    img.convertTo(img, CV_MAKETYPE(CV_64F, img.channels()));
    if (img.channels() > 1) {
      std::vector<cv::Mat> channels;
      cv::split(img, channels);
      for_each(channels.begin(), channels.end(), [&](cv::Mat& ch) {
        // gaussian noise image
        cv::randn(noise, this->mean_, this->sigma_);
        ch += noise;
      });
      cv::merge(channels, img);
    } else {
      // gaussian noise image
      cv::randn(noise, this->mean_, this->sigma_);
      img += noise;
    }
    img.convertTo(img, type);
  }

  using ImageOperator::apply;
  using ImageOperator::name;

  /// @brief Create the operator.
  /// @param s Standard deviation of the noise.
  /// @param m Mean of the noise.
  /// @return The operator.
  static ImageOperatorPtr create(double s, double m = 0) { return ImageOperatorPtr(new GaussianNoiseOperator(s, m)); }
};

}  // namespace lsfm
