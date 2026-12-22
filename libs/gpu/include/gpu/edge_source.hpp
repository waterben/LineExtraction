//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file edge_source.hpp
/// @brief An edge source that runs on the CPU or on a CUDA device, as the backend policy decides per image.

#pragma once

#include <edge/edge_source.hpp>
#include <gpu/backend.hpp>
#include <gpu/detail/edge_stage.hpp>
#include <imgproc/derivative_gradient.hpp>

#include <algorithm>
#include <string>
#include <type_traits>
#include <utility>

namespace lsfm {

namespace detail {

/// @brief True for a suppression that has a counterpart on the device.
/// @tparam NMS The suppression policy of `NonMaximaSuppression`.
template <class NMS>
struct HasDeviceSuppression : std::false_type {};

template <class DT>
struct HasDeviceSuppression<FastNMS8<short, int, DT>> : std::true_type {};

template <class DT>
struct HasDeviceSuppression<FastNMS4<short, int, DT>> : std::true_type {};

/// @brief What the device path has to know of a CPU edge source's type; not supported unless specialized.
/// @tparam CPU The CPU edge source.
template <class CPU>
struct EdgeSourceTraits {
  static constexpr bool kSupported = false;
};

template <class DT, template <class, class> class GO, template <class, class> class DO, class NT, class NMS>
struct EdgeSourceTraits<EdgeSourceGRAD<DerivativeGradient<uchar, short, int, DT, GO, QuadraticMagnitude, DO>,
                                       NonMaximaSuppression<short, int, NT, NMS>>> {
  // Another backend applies the kernels, so the derivative has to give them.
  static constexpr bool kSupported = HasDeviceSuppression<NMS>::value && requires(const GO<uchar, short>& derivative) {
    derivative.derivativeKernel();
    derivative.smoothingKernel();
  };

  using DirectionOperator = DO<short, DT>;
};

}  // namespace detail

/// @brief An edge source that runs where the backend policy says: the CPU edge source it derives from, or the same
/// derivative, squared magnitude, non-maximum suppression and seed list on a CUDA device.
///
/// It takes the place of its CPU source as the edge source type of a line detector:
///
/// @code{cpp}
/// lsfm::LsdEL<float, lsfm::Vec2, lsfm::Vec2i, lsfm::SwitchedSobelEdgeSource<float>> detector;
/// detector.edgeSource().policy(lsfm::BackendPolicy::from_environment());
/// detector.detect(image);
/// @endcode
///
/// Options, constructors, constants and types are the CPU source's, and every result is equal to the CPU source's on
/// either backend. The policy is mode auto with the default threshold until `policy` sets another one; it is asked
/// per image about the operation `edges.<derivative>.<taps>`, such as `edges.sobel.3`.
///
/// In every mode the CPU runs an image that is not `CV_8UC1`, is a region of a larger one or is not larger than the
/// kernel's reach; a kernel of more than `kMaxGpuKernelTaps` taps, or whose response to an 8-bit image can exceed
/// 27145, as a Sobel of 7 taps does; `es_use_dir`; and an `nms_border` below 1 or that leaves no pixel.
/// `choice` names the cause.
///
/// @note Read the results through this class. After an image on the device, `responseFilter()` and `pixelExtractor()`
/// hold the current options but not the image's results.
/// @note The derivatives and the magnitude stay on the device until they are first read. A getter that reads them, and
/// `policy` where they are not read yet, throws `cv::Exception` when the device fails then.
/// @tparam CPU An `EdgeSourceGRAD` of a `DerivativeGradient<uchar, short, int, ...>` with `QuadraticMagnitude` and a
/// derivative that gives its kernels, and of a `NonMaximaSuppression<short, int, ...>` with `FastNMS8` or `FastNMS4`.
template <class CPU>
class SwitchedEdgeSource : public CPU {
  using Traits = detail::EdgeSourceTraits<CPU>;
  static_assert(Traits::kSupported, "this CPU edge source has no counterpart on the GPU");

 public:
  /// @brief The CPU edge source this one derives from.
  using CpuSource = CPU;

  /// @brief Create an edge source with the CPU source's default options.
  /// @throws std::runtime_error When `BackendContext::detect` does, for a calibration file that cannot be read.
  SwitchedEdgeSource() = default;

  using CPU::CPU;

  /// @brief Destroy the edge source and the device state it holds.
  ~SwitchedEdgeSource() override = default;

  /// @brief An edge source holds device state and is not copyable.
  SwitchedEdgeSource(const SwitchedEdgeSource&) = delete;

  /// @brief An edge source holds device state and is not assignable.
  /// @return The edge source assigned to; the function is deleted.
  SwitchedEdgeSource& operator=(const SwitchedEdgeSource&) = delete;

  /// @brief Decide the next images with another policy on this machine.
  ///
  /// The last image's results stay readable: what is still on the device is downloaded first.
  /// @param policy What the caller asks for.
  /// @throws cv::Exception When that download fails; the policy is then unchanged.
  /// @throws std::runtime_error When `BackendContext::detect` does, for a calibration file that cannot be read.
  void policy(const BackendPolicy& policy) { stage_.policy(policy, BackendContext::detect(policy)); }

  /// @brief Decide the next images with another policy and a given context, which tests use.
  /// @param policy What the caller asks for.
  /// @param context What the machine offers; its warner and calibration must outlive the edge source.
  /// @throws cv::Exception When the download of the last image's results fails; the policy is then unchanged.
  void policy(const BackendPolicy& policy, const BackendContext& context) { stage_.policy(policy, context); }

  /// @brief The policy the next image is decided with.
  /// @return What the caller asked for last.
  [[nodiscard]] const BackendPolicy& policy() const { return stage_.policy(); }

  /// @brief The backend of the last `process`.
  /// @return The CPU before the first call.
  [[nodiscard]] Backend backend() const { return stage_.choice().backend; }

  /// @brief The choice of the last `process` and why.
  /// @return The choice; its backend is the CPU before the first call.
  [[nodiscard]] const BackendChoice& choice() const { return stage_.choice(); }

  /// @brief Compute the edges of an image on the backend the policy chooses for its size.
  /// @param img The image.
  void process(const cv::Mat& img) override {
    direction_.release();
    if (!stage_.process(img, request())) CPU::process(img);
  }

  /// @brief All results of the gradient.
  /// @return `gx`, `gy`, `mag` and `dir` with their ranges, as the CPU source gives them.
  FilterResults results() const override {
    if (!stage_.on_device()) return CPU::results();
    const auto& gradient = this->responseFilter();
    FilterResults ret;
    ret["gx"] = FilterData(gx(), gradient.gradientRange());
    ret["gy"] = FilterData(gy(), gradient.gradientRange());
    ret["mag"] = FilterData(magnitude(), gradient.magnitudeRange());
    ret["dir"] = FilterData(direction(), gradient.directionRange());
    return ret;
  }

  /// @brief The x derivative of the last image.
  /// @return A `CV_16S` image.
  cv::Mat gx() const override { return stage_.on_device() ? stage_.gx() : CPU::gx(); }

  /// @brief The y derivative of the last image.
  /// @return A `CV_16S` image.
  cv::Mat gy() const override { return stage_.on_device() ? stage_.gy() : CPU::gy(); }

  /// @brief The squared magnitude of the last image.
  /// @return A `CV_32S` image.
  cv::Mat magnitude() const override { return stage_.on_device() ? stage_.magnitude() : CPU::magnitude(); }

  /// @brief The largest squared magnitude inside the border.
  /// @return The maximum.
  double magnitudeMax() const override { return stage_.on_device() ? stage_.magnitude_max() : CPU::magnitudeMax(); }

  /// @brief The direction of the last image, computed on the CPU from the derivatives when first read.
  /// @return An image of the CPU source's direction type.
  cv::Mat direction() const override {
    if (!stage_.on_device()) return CPU::direction();
    if (direction_.empty()) Traits::DirectionOperator::process(stage_.gx(), stage_.gy(), direction_);
    return direction_;
  }

  /// @brief The direction map of the last image.
  /// @return A `CV_8S` image, -1 where no edge is kept.
  cv::Mat directionMap() const override { return stage_.on_device() ? stage_.direction_map() : CPU::directionMap(); }

  /// @brief The seeds of the last image.
  /// @return Their linear indices in row-major order.
  const IndexVector& seeds() const override { return stage_.on_device() ? stage_.seeds() : CPU::seeds(); }

  /// @brief The name of the edge source.
  /// @return `switched_` and the CPU source's name.
  std::string name() const override { return "switched_" + CPU::name(); }

 private:
  /// @brief The settings of the CPU source as they are now.
  /// @return The request for the device path.
  detail::EdgeRequest request() {
    const auto& gradient = this->responseFilter();
    const auto& suppression = this->pixelExtractor();
    detail::EdgeRequest request;
    request.derivative = gradient.derivative().name();
    request.derivative_kernel = gradient.derivative().derivativeKernel();
    request.smoothing_kernel = gradient.derivative().smoothingKernel();
    request.use_direction = this->valueUseDir().getInt() != 0;
    // As NonMaximaSuppression::process turns its relative thresholds into absolute ones.
    request.low = std::max(gradient.magnitudeThreshold(suppression.thresholdLow()), 0);
    request.high = std::max(gradient.magnitudeThreshold(suppression.thresholdHigh()), 0);
    if (request.low > request.high) std::swap(request.low, request.high);
    request.border = suppression.border();
    request.directions = CPU::NUM_DIR;
    return request;
  }

  detail::EdgeStage stage_{};
  mutable cv::Mat direction_{};
};

/// @brief The switched counterpart of the edge source the line detectors use by default.
/// @tparam FT The floating-point type of the detector.
/// @tparam NMS The suppression: `FastNMS8`, or `FastNMS4` as `LsdHough` uses by default.
template <class FT, class NMS = FastNMS8<short, int, FT>>
using SwitchedSobelEdgeSource =
    SwitchedEdgeSource<EdgeSourceGRAD<DerivativeGradient<uchar, short, int, FT, SobelDerivative, QuadraticMagnitude>,
                                      NonMaximaSuppression<short, int, FT, NMS>>>;

}  // namespace lsfm
