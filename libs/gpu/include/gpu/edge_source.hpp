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
#include <edge/threshold_estimator.hpp>
#include <edge/zc.hpp>
#include <gpu/backend.hpp>
#include <gpu/detail/edge_stage.hpp>
#include <imgproc/derivative_gradient.hpp>
#include <imgproc/laplace.hpp>

#include <algorithm>
#include <cstddef>
#include <string>
#include <type_traits>
#include <vector>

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

/// @brief True for a detector of zero crossings that has a counterpart on the device.
/// @tparam ZC The detector policy of `ZeroCrossing`.
template <class ZC>
struct HasDeviceCrossing : std::false_type {};

template <class DT, template <class, class> class EM, template <class, class> class P>
struct HasDeviceCrossing<FastZC<short, short, DT, NCC_BASIC, EM, P>>
    : std::bool_constant<std::is_same_v<EM<short, DT>, EZCMap8<short, DT>> ||
                         std::is_same_v<EM<short, DT>, EZCMap4<short, DT>>> {
  static constexpr bool kNearest = true;
  static constexpr bool kSinglePrecision = std::is_same_v<DT, float>;
  static_assert(kSinglePrecision || std::is_same_v<DT, double>, "the device computes in float or double");
};

template <class DT, template <class, class> class EM, template <class, class> class P>
struct HasDeviceCrossing<FastZC<short, short, DT, NCC_NONE, EM, P>>
    : HasDeviceCrossing<FastZC<short, short, DT, NCC_BASIC, EM, P>> {
  static constexpr bool kNearest = false;
};

/// @brief True for a Laplacian that has a counterpart on the device.
/// @tparam LAPLACE The Laplacian filter.
template <class LAPLACE>
struct HasDeviceLaplace : std::false_type {};

template <>
struct HasDeviceLaplace<LaplaceSimple<uchar, short>> : std::true_type {};

template <>
struct HasDeviceLaplace<LoG<uchar, short>> : std::true_type {};

template <>
struct HasDeviceLaplace<LaplaceCV<uchar, short>> : std::true_type {};

/// @brief What the device path has to know of a gradient's type; not supported unless specialized.
/// @tparam GRAD The gradient filter.
template <class GRAD>
struct GradientTraits {
  static constexpr bool kSupported = false;
};

template <class DT, template <class, class> class GO, template <class, class> class DO>
struct GradientTraits<DerivativeGradient<uchar, short, int, DT, GO, QuadraticMagnitude, DO>> {
  // Another backend applies the kernels, so the derivative has to give them.
  static constexpr bool kSupported = requires(const GO<uchar, short>& derivative) {
    derivative.derivativeKernel();
    derivative.smoothingKernel();
  };

  using DirectionOperator = DO<short, DT>;
};

/// @brief The part of a request that describes the gradient and the frame without edges.
/// @tparam CPU The CPU edge source.
/// @param source The source with its current settings.
/// @return The request, whose thresholds are to be set.
template <class CPU>
EdgeRequest gradient_request(const CPU& source) {
  const auto& derivative = source.responseFilter().derivative();
  EdgeRequest request;
  request.derivative = derivative.name();
  request.derivative_kernel = derivative.derivativeKernel();
  request.smoothing_kernel = derivative.smoothingKernel();
  request.border = source.pixelExtractor().border();
  request.directions = CPU::NUM_DIR;
  return request;
}

/// @brief Set the absolute thresholds as the CPU sources do: not below 0, and the smaller one first.
/// @param request The request.
/// @param low One threshold.
/// @param high The other one.
inline void set_thresholds(EdgeRequest& request, int low, int high) {
  request.low = std::max(std::min(low, high), 0);
  request.high = std::max(std::max(low, high), 0);
}

/// @brief What the device path has to know of a CPU edge source's type; not supported unless specialized.
/// @tparam CPU The CPU edge source.
template <class CPU>
struct EdgeSourceTraits {
  static constexpr bool kSupported = false;
};

template <class GRAD, class DT, class NMS>
struct EdgeSourceTraits<EdgeSourceGRAD<GRAD, NonMaximaSuppression<short, int, DT, NMS>>> : GradientTraits<GRAD> {
  static constexpr bool kSupported = GradientTraits<GRAD>::kSupported && HasDeviceSuppression<NMS>::value;

  /// @brief The filters of a source, which its operation name is made of.
  /// @tparam CPU The CPU edge source.
  /// @param source The source.
  /// @return The request, whose thresholds and options are to be set.
  template <class CPU>
  static EdgeRequest filters(const CPU& source) {
    return gradient_request(source);
  }

  /// @brief The settings of a source as they are now.
  /// @tparam CPU The CPU edge source.
  /// @param source The source.
  /// @return The request for the device path.
  template <class CPU>
  static EdgeRequest request(CPU& source) {
    EdgeRequest request = filters(source);
    const auto& gradient = source.responseFilter();
    const auto& suppression = source.pixelExtractor();
    request.use_direction = source.valueUseDir().getBool();
    set_thresholds(request, gradient.magnitudeThreshold(suppression.thresholdLow()),
                   gradient.magnitudeThreshold(suppression.thresholdHigh()));
    return request;
  }

  /// @brief Add the results that are not the gradient's: there are none.
  /// @tparam CPU The CPU edge source.
  /// @param source The source.
  /// @param stage The device path with the last image's results.
  /// @param results The results to add to.
  template <class CPU>
  static void add_results([[maybe_unused]] const CPU& source,
                          [[maybe_unused]] const EdgeStage& stage,
                          [[maybe_unused]] FilterResults& results) {}
};

template <class LAPLACE, class GRAD, class DT, class ZC>
struct EdgeSourceTraits<EdgeSourceLAPLACE<LAPLACE, GRAD, ZeroCrossing<short, short, DT, ZC>>> : GradientTraits<GRAD> {
  static constexpr bool kSupported =
      GradientTraits<GRAD>::kSupported && HasDeviceLaplace<LAPLACE>::value && HasDeviceCrossing<ZC>::value;

  /// @brief The filters of a source, which its operation name is made of.
  /// @tparam CPU The CPU edge source.
  /// @param source The source.
  /// @return The request, whose thresholds and options are to be set.
  template <class CPU>
  static EdgeRequest filters(const CPU& source) {
    EdgeRequest request = gradient_request(source);
    CrossingRequest crossing;
    crossing.laplace = source.laplaceFilter().name();
    crossing.kernel = source.laplaceFilter().kernel();
    request.crossing = crossing;
    return request;
  }

  /// @brief The settings of a source as they are now.
  /// @tparam CPU The CPU edge source.
  /// @param source The source.
  /// @return The request for the device path.
  template <class CPU>
  static EdgeRequest request(CPU& source) {
    EdgeRequest request = filters(source);
    const LAPLACE& laplace = source.laplaceFilter();
    const auto& crossings = source.pixelExtractor();
    const int options = source.valueDirOps().getInt();
    request.use_direction = options == ESDO_DIR;
    set_thresholds(request, laplace.laplaceThreshold(crossings.thresholdLow()),
                   laplace.laplaceThreshold(crossings.thresholdHigh()));
    CrossingRequest crossing = request.crossing.value_or(CrossingRequest{});
    crossing.along_gradient = options == ESDO_GXGY;
    crossing.nearest = HasDeviceCrossing<ZC>::kNearest;
    crossing.single_precision = HasDeviceCrossing<ZC>::kSinglePrecision;
    request.crossing = crossing;
    return request;
  }

  /// @brief Add the results that are not the gradient's: the Laplacian.
  /// @tparam CPU The CPU edge source.
  /// @param source The source.
  /// @param stage The device path with the last image's results.
  /// @param results The results to add to.
  template <class CPU>
  static void add_results(const CPU& source, const EdgeStage& stage, FilterResults& results) {
    results["laplace"] = FilterData(stage.laplace(), source.laplaceFilter().laplaceRange());
  }
};

}  // namespace detail

/// @brief An edge source that runs where the backend policy says: the CPU edge source it derives from, or the same
/// derivative, squared magnitude, edge pixels and seed list on a CUDA device. The edge pixels are those of a
/// non-maximum suppression of the gradient, or the zero crossings of a Laplacian.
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
/// per image about the operation `edges.<derivative>.<taps>`, such as `edges.sobel.3`, to which a source of zero
/// crossings adds its Laplacian, as in `edges.sobel.3.laplace.3`.
///
/// In every mode the CPU runs an image that is not `CV_8UC1`, is a region of a larger one or is not larger than the
/// kernel's reach; a derivative of more than `kMaxGpuKernelTaps` taps; a Sobel of 9 taps or more, whose weights have
/// fractions and whose responses the two backends could round differently; `es_use_dir`, or `es_dir_ops` 2; an
/// `nms_border` that leaves no pixel; a derivative or a Laplacian whose response to an 8-bit image can exceed 2^24; and
/// a Laplacian of more than 11x11 weights, or 7x7 on a CPU without SSE3. `choice` names the cause.
///
/// @note Read the results through this class. After an image on the device, `responseFilter()`, `laplaceFilter()` and
/// `pixelExtractor()` hold the current options but not the image's results.
/// @note The derivatives, the magnitude and the Laplacian stay on the device until they are first read. A getter that
/// reads them, and `policy` where they are not read yet, throws `cv::Exception` when the device fails then.
/// `hysteresis`, `hysteresis_binary`, `threshold` and `magnitudeMax` turn to the CPU instead, and the context's warner
/// says so; the last two throw as well where the magnitude they then need cannot be downloaded.
/// @tparam CPU An `EdgeSourceGRAD` of a `DerivativeGradient<uchar, short, int, ...>` with `QuadraticMagnitude` and a
/// derivative that gives its kernels, and of a `NonMaximaSuppression<short, int, ...>` with `FastNMS8` or `FastNMS4`;
/// or an `EdgeSourceLAPLACE` of a `LaplaceSimple`, `LoG` or `LaplaceCV<uchar, short>`, of such a gradient, and of a
/// `ZeroCrossing<short, short, ...>` with a `FastZC` that takes `NCC_BASIC` or `NCC_NONE` and `EZCMap8` or `EZCMap4`.
template <class CPU>
class SwitchedEdgeSource : public CPU {
  using Traits = detail::EdgeSourceTraits<CPU>;
  static_assert(Traits::kSupported, "this CPU edge source has no counterpart on the GPU");

 public:
  /// @brief The CPU edge source this one derives from.
  using CpuSource = CPU;

  /// @brief Create an edge source with the CPU source's default options.
  ///
  /// Without a call of `policy`, the first image asks for this machine's context, and `process` throws
  /// `std::runtime_error` where `BackendContext::detect` does, for a calibration file that cannot be read.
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

  /// @brief The operation the policy is asked about with the current filters, the name a calibration holds.
  /// @return `edges.<derivative>.<taps>`, and for zero crossings the same of the Laplacian behind it.
  [[nodiscard]] std::string operation() const {
    return detail::edge_operation(Traits::filters(static_cast<const CPU&>(*this)));
  }

  /// @brief Compute the edges of an image on the backend the policy chooses for its size.
  /// @param img The image.
  void process(const cv::Mat& img) override {
    direction_.release();
    if (!stage_.process(img, Traits::request(static_cast<CPU&>(*this)))) CPU::process(img);
  }

  /// @brief All results of the filters.
  /// @return `gx`, `gy`, `mag` and `dir`, and `laplace` of a source that has one, with their ranges, as the CPU source
  /// gives them.
  FilterResults results() const override {
    if (!stage_.on_device()) return CPU::results();
    const auto& gradient = this->responseFilter();
    FilterResults ret;
    ret["gx"] = FilterData(gx(), gradient.gradientRange());
    ret["gy"] = FilterData(gy(), gradient.gradientRange());
    ret["mag"] = FilterData(magnitude(), gradient.magnitudeRange());
    ret["dir"] = FilterData(direction(), gradient.directionRange());
    Traits::add_results(static_cast<const CPU&>(*this), stage_, ret);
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

  /// @brief The largest squared magnitude the CPU source gives, found on the device after an image there: that inside
  /// the border for a suppression, and that of the whole image for zero crossings.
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
  /// @return A `CV_8S` image, negative where no edge is kept.
  cv::Mat directionMap() const override { return stage_.on_device() ? stage_.direction_map() : CPU::directionMap(); }

  /// @brief The seeds of the last image.
  /// @return Their linear indices in the CPU source's order, which is row-major for a suppression.
  const IndexVector& seeds() const override { return stage_.on_device() ? stage_.seeds() : CPU::seeds(); }

  /// @brief The threshold an estimator finds in the last image's squared magnitude, counted on the device after an
  /// image there.
  /// @tparam N The estimator's number of bins; the CPU counts more than 4096.
  /// @tparam FT The estimator's floating-point type, `float` or `double`.
  /// @param estimator The estimator, whose range is one of the squared magnitude.
  /// @return What `estimator.process(magnitude())` returns.
  template <int N, class FT>
  [[nodiscard]] int threshold(const ThresholdOtsu<int, N, FT>& estimator) const {
    static_assert(std::is_same_v<FT, float> || std::is_same_v<FT, double>, "the device computes in float or double");
    if (stage_.on_device()) {
      std::vector<std::size_t> bins(static_cast<std::size_t>(N));
      std::vector<int> tops;
      if (stage_.histogram(estimator.lower(), estimator.scale(), std::is_same_v<FT, float>, bins, tops)) {
        return estimator.processHistogram(bins.data(), tops.data(), static_cast<int>(stage_.direction_map().total()));
      }
    }
    return estimator.process(magnitude());
  }

  /// @brief The direction map of the edges that are connected to a seed, linked on the device after an image there.
  /// @return A `CV_8S` image, -1 where no linked edge is.
  cv::Mat hysteresis() const override {
    cv::Mat linked;
    return stage_.hysteresis(linked) ? linked : CPU::hysteresis();
  }

  /// @brief The edges that are connected to a seed, linked on the device after an image there.
  /// @return A `CV_8U` image, 1 for a linked edge and 0 elsewhere.
  cv::Mat hysteresis_binary() const override {
    cv::Mat linked;
    return stage_.hysteresis_binary(linked) ? linked : CPU::hysteresis_binary();
  }

  /// @brief The name of the edge source.
  /// @return `switched_` and the CPU source's name.
  std::string name() const override { return "switched_" + CPU::name(); }

 private:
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

/// @brief A switched edge source that finds the zero crossings of a Laplacian, with a Sobel gradient.
/// @tparam FT The floating-point type of the detector.
/// @tparam LAPLACE The Laplacian: `LaplaceSimple`, `LoG` or `LaplaceCV`, from `uchar` to `short`.
/// @tparam ZC The detector of the crossings, a `FastZC`.
template <class FT, class LAPLACE = LaplaceSimple<uchar, short>, class ZC = FastZC<short, short, FT>>
using SwitchedLaplaceEdgeSource =
    SwitchedEdgeSource<EdgeSourceLAPLACE<LAPLACE,
                                         DerivativeGradient<uchar, short, int, FT, SobelDerivative, QuadraticMagnitude>,
                                         ZeroCrossing<short, short, FT, ZC>>>;

}  // namespace lsfm
