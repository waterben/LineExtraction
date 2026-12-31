//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file pc_sqf.hpp
/// @brief Phase Congruency using Spherical Quadrature Filters.
///
/// Implements phase congruency computation using Spherical Quadrature Filters
/// (difference of Poisson kernels) in both frequency and spatial domains.
/// Includes variants with Laplacian-based phase congruency for improved
/// edge localization.
/// Contains:
/// - PCSqf: Phase Congruency with SQF in frequency domain
/// - PCLSqf: Phase Congruency with Laplacian in frequency domain
/// - PCLSq: Phase Congruency with Laplacian in spatial domain

#pragma once

#include <imgproc/laplace.hpp>
#include <imgproc/phase_congruency.hpp>
#include <imgproc/quadratureS.hpp>
#include <imgproc/quadratureSF.hpp>
#include <utility/check.hpp>
#include <utility/limit.hpp>
#include <utility/matlab_helpers.hpp>

namespace lsfm {

/// @brief Phase Congruency detector using Spherical Quadrature Filters.
///
/// Implements multi-scale phase congruency using difference of Poisson (DoP)
/// kernels in the frequency domain. This approach combines the benefits of
/// spherical quadrature filters with Kovesi-style phase congruency weighting.
/// Features:
/// - Multi-scale filter bank with DoP kernels
/// - Frequency spread weighting
/// - Automatic noise estimation
/// - FFT-based processing for efficiency
/// @tparam IT Input image pixel type.
/// @tparam FT Floating-point type for computations.
/// @tparam P Phase computation policy (default: Polar).
/// @see QuadratureSF Base spherical quadrature filter
/// @see PhaseCongruencyI Phase congruency interface
template <class IT = uchar, class FT = float, template <typename, typename> class P = Polar>
class PCSqf : public PhaseCongruencyI<FT>, public QuadratureSF<IT, FT, P> {
  std::vector<cv::Mat_<std::complex<FT>>> fo_;  ///< @brief Odd filters per scale.
  std::vector<cv::Mat_<FT>> fe_;                ///< @brief Even filters per scale.

  cv::Mat_<FT> weight;  ///< @brief Frequency spread weighting.
  cv::Mat_<FT> sumAn;   ///< @brief Sum of amplitudes across scales.
  cv::Mat_<FT> zeros;   ///< @brief Zero matrix for max operations.

  mutable bool pc_done_;     ///< @brief Phase congruency computed flag.
  mutable cv::Mat_<FT> pc_;  ///< @brief Cached phase congruency.

  FT k_;        ///< @brief Noise threshold multiplier.
  FT g_;        ///< @brief Frequency spread weighting gain.
  FT cutOff_;   ///< @brief Frequency spread weighting cutoff.
  FT dGain_;    ///< @brief Frequency deviation penalty.
  FT nMethod_;  ///< @brief Noise estimation method.
  FT eps_;      ///< @brief Small value to avoid division by zero.
  FT T_;        ///< @brief Estimated noise threshold.
  int nscale_;  ///< @brief Number of filter scales.

  /// @brief Refuse a number of scales outside 1 to 16.
  ///
  /// Every scale costs a filter of the image's size, so a large number neither
  /// returns nor fits into memory.
  /// @param nscale Number of scales.
  /// @return The value.
  /// @throws cv::Exception If the value is outside.
  static int checkScales(int nscale) { return checkBetween("grad_numScales", nscale, 1, 16); }

  using QuadratureSF<IT, FT, P>::imgf_;

  using QuadratureSF<IT, FT, P>::o_;
  using QuadratureSF<IT, FT, P>::phase_;
  using QuadratureSF<IT, FT, P>::dir_;
  using QuadratureSF<IT, FT, P>::ox_;
  using QuadratureSF<IT, FT, P>::oy_;
  using QuadratureSF<IT, FT, P>::e_;
  using QuadratureSF<IT, FT, P>::energy_;
  using QuadratureSF<IT, FT, P>::rows_;
  using QuadratureSF<IT, FT, P>::cols_;
  using QuadratureSF<IT, FT, P>::rows_ext_;
  using QuadratureSF<IT, FT, P>::cols_ext_;

  using QuadratureSF<IT, FT, P>::kspacing_;
  using QuadratureSF<IT, FT, P>::scale_;
  using QuadratureSF<IT, FT, P>::muls_;

  using QuadratureSF<IT, FT, P>::odd_done_;
  using QuadratureSF<IT, FT, P>::energy_done_;
  using QuadratureSF<IT, FT, P>::dir_done_;
  using QuadratureSF<IT, FT, P>::phase_done_;
  using QuadratureSF<IT, FT, P>::even_done_;

  /// @brief Update filter bank for new image size.
  ///
  /// Creates DoP filters for each scale in frequency domain.
  /// @param img Input image (for size).
  /// @param force If true, always rebuild; if false, only if size changed.
  /// @return True if filters were updated, false otherwise.
  bool updateFilter(const cv::Mat& img, bool force = true) {
    // if force is of, only renew if image size has changed. The base constructor sets a size too, but builds only the
    // base's filters: until this class has its own, the size says nothing.
    if (!force && !fe_.empty() && img.rows == rows_ && img.cols == cols_) return false;

    rows_ = img.rows;
    cols_ = img.cols;
    rows_ext_ = cv::getOptimalDFTSize(img.rows);
    cols_ext_ = cv::getOptimalDFTSize(img.cols);

    fe_.resize(static_cast<size_t>(nscale_));
    fo_.resize(static_cast<size_t>(nscale_));
    for (int i = 0; i != nscale_; ++i) {
      fe_[static_cast<size_t>(i)] = ifftshift(QuadratureSF<IT, FT, P>::createFilter(
          rows_ext_, cols_ext_, kspacing_, scale_ + static_cast<FT>(i), muls_, QuadratureSF<IT, FT, P>::dopf));
      fo_[static_cast<size_t>(i)] = ifftshift(QuadratureSF<IT, FT, P>::createFilterC(
          rows_ext_, cols_ext_, kspacing_, scale_ + static_cast<FT>(i), muls_, QuadratureSF<IT, FT, P>::docpf));
    }

    sumAn = cv::Mat_<FT>::zeros(rows_, cols_);
    ox_ = cv::Mat_<FT>::zeros(rows_, cols_);
    oy_ = cv::Mat_<FT>::zeros(rows_, cols_);
    e_ = cv::Mat_<FT>::zeros(rows_, cols_);
    zeros = cv::Mat_<FT>::zeros(rows_, cols_);
    return true;
  }

  /// @brief Initialize ValueManager parameters.
  void init() {
    this->add("grad_numScales", std::bind(&PCSqf::numScales, this, std::placeholders::_1), "Number of scales.");
    this->add("grad_k", std::bind(&PCSqf::k, this, std::placeholders::_1), "k.");
    this->add("grad_cutOff", std::bind(&PCSqf::cutOff, this, std::placeholders::_1), "cutOff.");
    this->add("grad_g", std::bind(&PCSqf::g, this, std::placeholders::_1), "g.");
    this->add("grad_deviationGain", std::bind(&PCSqf::deviationGain, this, std::placeholders::_1), "deviationGain.");
    this->add("grad_noiseMethod", std::bind(&PCSqf::noiseMethod, this, std::placeholders::_1),
              "Noise method: 0 = none, -1 = dsdf, -2 = sdf, > 0 = threshold.");
  }


 public:
  /// @brief Input image type.
  typedef IT img_type;
  /// @brief Gradient type.
  typedef FT grad_type;
  /// @brief Magnitude type.
  typedef FT mag_type;
  /// @brief Energy type.
  typedef FT energy_type;
  /// @brief Direction type.
  typedef FT dir_type;
  /// @brief Phase type.
  typedef FT phase_type;

  /// @brief Intensity value range.
  typedef Range<IT> IntensityRange;
  /// @brief Gradient value range.
  typedef Range<FT> GradientRange;
  /// @brief Magnitude value range.
  typedef Range<FT> MagnitudeRange;
  /// @brief Energy value range.
  typedef Range<FT> EnergyRange;
  /// @brief Direction value range.
  typedef Range<FT> DirectionRange;
  /// @brief Phase value range.
  typedef Range<FT> PhaseRange;

  /// @brief Construct Phase Congruency detector with SQF.
  /// @param scale Base filter scale (default: 1).
  /// @param muls Scale multiplier (default: 2).
  /// @param kernel_spacing Kernel sampling spacing (default: 1).
  /// @param nscale Number of scales (default: 4).
  /// @param kn Noise threshold multiplier (default: 3).
  /// @param cutOff Frequency spread weighting cutoff (default: 0.5).
  /// @param g Frequency spread weighting gain (default: 10).
  /// @param deviationGain Frequency deviation penalty (default: 1.5).
  /// @param noiseMethod Noise estimation: -1=median, -2=Rayleigh, >=0=fixed.
  /// @param int_lower Minimum input intensity.
  /// @param int_upper Maximum input intensity.
  PCSqf(FT scale = 1,
        FT muls = 2,
        FT kernel_spacing = 1,
        int nscale = 4,
        FT kn = 3,
        FT cutOff = 0.5,
        FT g = 10,
        FT deviationGain = static_cast<FT>(1.5),
        double noiseMethod = -1,
        IT int_lower = std::numeric_limits<IT>::lowest(),
        IT int_upper = std::numeric_limits<IT>::max())
      : QuadratureSF<IT, FT, P>(scale, muls, kernel_spacing, int_lower, int_upper),
        fo_(),
        fe_(),
        weight(),
        sumAn(),
        zeros(),
        pc_done_(false),
        pc_(),
        k_(kn),
        g_(g),
        cutOff_(cutOff),
        dGain_(deviationGain),
        nMethod_(static_cast<FT>(noiseMethod)),
        eps_(static_cast<FT>(0.0001)),
        T_(0),
        nscale_(checkScales(nscale)) {
    init();
  }

  /// @brief Construct with scale-space parameters.
  /// @param scale Base scale.
  /// @param l Scale ratio (lambda).
  /// @param k Scale index.
  /// @param kernel_spacing Kernel sampling spacing.
  /// @param nscale Number of scales.
  /// @param kn Noise threshold multiplier.
  /// @param cutOff Frequency spread weighting cutoff.
  /// @param g Frequency spread weighting gain.
  /// @param deviationGain Frequency deviation penalty.
  /// @param noiseMethod Noise estimation method.
  /// @param int_lower Minimum input intensity.
  /// @param int_upper Maximum input intensity.
  PCSqf(FT scale,
        FT l,
        int k,
        FT kernel_spacing,
        int nscale,
        FT kn,
        FT cutOff,
        FT g,
        FT deviationGain,
        double noiseMethod,
        IT int_lower = std::numeric_limits<IT>::lowest(),
        IT int_upper = std::numeric_limits<IT>::max())
      : QuadratureSF<IT, FT, P>(scale, l, k, kernel_spacing, int_lower, int_upper),
        fo_(),
        fe_(),
        weight(),
        sumAn(),
        zeros(),
        pc_done_(false),
        pc_(),
        k_(kn),
        g_(g),
        cutOff_(cutOff),
        dGain_(deviationGain),
        nMethod_(noiseMethod),
        eps_(static_cast<FT>(0.0001)),
        T_(0),
        nscale_(checkScales(nscale)) {
    init();
  }

  /// @brief Construct from name-value parameter list.
  /// @param options Vector of parameter name-value pairs.
  /// @param int_lower Minimum input intensity.
  /// @param int_upper Maximum input intensity.
  PCSqf(const ValueManager::NameValueVector& options,
        img_type int_lower = std::numeric_limits<img_type>::lowest(),
        img_type int_upper = std::numeric_limits<img_type>::max())
      : QuadratureSF<IT, FT, P>(static_cast<FT>(1), static_cast<FT>(2), static_cast<FT>(1), int_lower, int_upper),
        fo_(),
        fe_(),
        weight(),
        sumAn(),
        zeros(),
        pc_done_(false),
        pc_(),
        k_(3),
        g_(10),
        cutOff_(0.5),
        dGain_(1.5),
        nMethod_(-1),
        eps_(static_cast<FT>(0.0001)),
        T_(0),
        nscale_(4) {
    init();
    this->value(options);
  }

  /// @brief Construct from initializer list of parameters.
  /// @param options Initializer list of parameter name-value pairs.
  /// @param int_lower Minimum input intensity.
  /// @param int_upper Maximum input intensity.
  PCSqf(ValueManager::InitializerList options,
        img_type int_lower = std::numeric_limits<img_type>::lowest(),
        img_type int_upper = std::numeric_limits<img_type>::max())
      : QuadratureSF<IT, FT, P>(static_cast<FT>(1), static_cast<FT>(2), static_cast<FT>(1), int_lower, int_upper),
        fo_(),
        fe_(),
        weight(),
        sumAn(),
        zeros(),
        pc_done_(false),
        pc_(),
        k_(3),
        g_(10),
        cutOff_(0.5),
        dGain_(1.5),
        nMethod_(-1),
        eps_(static_cast<FT>(0.0001)),
        T_(0),
        nscale_(4) {
    init();
    this->value(options);
  }

  /// @brief Get or set number of filter scales.
  /// @param ns Optional new value, from 1 to 16.
  /// @return Current number of scales.
  /// @throws cv::Exception If the new value is outside 1 to 16; the old one then stays.
  Value numScales(const Value& ns = Value::NAV()) {
    if (ns.type()) {
      nscale_ = checkScales(ns.getInt());
      this->max_response();
    }
    return nscale_;
  }

  /// @brief Get or set noise threshold multiplier.
  /// @param kv Optional new value.
  /// @return Current k value.
  Value k(const Value& kv = Value::NAV()) {
    if (kv.type()) k_ = kv;
    return k_;
  }

  /// @brief Get or set frequency spread weighting cutoff.
  /// @param cutOff Optional new value.
  /// @return Current cutoff.
  Value cutOff(const Value& cutOff = Value::NAV()) {
    if (cutOff.type()) cutOff_ = cutOff;
    return cutOff_;
  }

  /// @brief Get or set frequency spread weighting gain.
  /// @param gv Optional new value.
  /// @return Current g value.
  Value g(const Value& gv = Value::NAV()) {
    if (gv.type()) g_ = gv;
    return g_;
  }

  /// @brief Get or set frequency deviation penalty.
  /// @param g Optional new value.
  /// @return Current deviation gain.
  Value deviationGain(const Value& g = Value::NAV()) {
    if (g.type()) dGain_ = g;
    return dGain_;
  }

  /// @brief Get or set noise estimation method.
  ///
  /// - -1: Median-based estimation
  /// - -2: Rayleigh distribution mode
  /// - >= 0: Fixed threshold value
  /// @param n Optional new value.
  /// @return Current noise method.
  Value noiseMethod(const Value& n = Value::NAV()) {
    if (n.type()) nMethod_ = n;
    return nMethod_;
  }

  /// @brief Process an image to compute phase congruency.
  ///
  /// Applies multi-scale DoP filter bank, accumulates responses,
  /// estimates noise, and computes frequency spread weighting.
  /// @param[in] img Input image.
  virtual void process(const cv::Mat& img) {
    cv::Mat_<FT> e, ox, oy, An, maxAn, tmp;
    cv::Mat_<std::complex<FT>> tmpc;

    if (!updateFilter(img, false)) {
      sumAn.setTo(0);
      e_.setTo(0);
      ox_.setTo(0);
      oy_.setTo(0);
    }

    odd_done_ = false;
    dir_done_ = false;
    even_done_ = true;
    phase_done_ = false;
    energy_done_ = false;
    pc_done_ = false;

    FT tau = 1;

    cv::Mat_<FT> src;
    if (img.type() != cv::DataType<FT>::type)
      img.convertTo(src, cv::DataType<FT>::type);
    else
      src = img;

    if (cols_ < cols_ext_ || rows_ < rows_ext_)
      cv::copyMakeBorder(src, src, 0, rows_ext_ - rows_, 0, cols_ext_ - cols_, cv::BORDER_REPLICATE);


#ifdef USE_PERIODIC_FFT  // slower, but removes artifacts
    imgf_ = perfft2<FT>(src);
#else
    imgf_ = fft2<FT>(src);
#endif

    for (int s = 0; s != nscale_; ++s) {
      e = real(ifft2(multiply(imgf_, fe_[static_cast<size_t>(s)])));
      tmpc = ifft2(multiply(imgf_, fo_[static_cast<size_t>(s)]));

      if (cols_ < cols_ext_ || rows_ < rows_ext_) {
        e.adjustROI(0, rows_ - rows_ext_, 0, cols_ - cols_ext_);
        tmpc.adjustROI(0, rows_ - rows_ext_, 0, cols_ - cols_ext_);
      }

      splitT(tmpc, oy, ox);

      cv::sqrt(e.mul(e) + ox.mul(ox) + oy.mul(oy), An);
      sumAn += An;
      e_ += e;
      ox_ += ox;
      oy_ += oy;

      if (s == 0) {
        if (nMethod_ == -1)
          tau = median(sumAn) / std::sqrt(std::log(static_cast<FT>(4)));
        else if (nMethod_ == -2)
          tau = rayleighMode(sumAn);
        An.copyTo(maxAn);
      } else
        maxAn = cv::max(maxAn, An);
    }

    cv::divide(sumAn, (maxAn + eps_), tmp);
    tmp -= 1;
    tmp /= (nscale_ - 1);
    cv::exp((cutOff_ - tmp) * g_, weight);
    weight += 1;
    weight = 1 / weight;

    if (nMethod_ >= 0)
      T_ = static_cast<FT>(nMethod_);
    else {
      FT totalTau = tau * (1 - std::pow(static_cast<FT>(1 / muls_), static_cast<FT>(nscale_))) / (1 - (1 / muls_));
      FT EstNoiseEnergyMean = totalTau * std::sqrt(static_cast<FT>(CV_PI) / 2);
      FT EstNoiseEnergySigma = totalTau * std::sqrt((4 - static_cast<FT>(CV_PI)) / 2);

      T_ = EstNoiseEnergyMean + k_ * EstNoiseEnergySigma;
    }
  }

  /// @brief Get phase congruency measure.
  ///
  /// Computes weighted, noise-compensated phase congruency:
  /// PC = weight * (1 - deviation) * (energy - T) / energy
  /// @return Phase congruency image [0, 1].
  cv::Mat phaseCongruency() const {
    if (!pc_done_) {
      this->energy();
      cv::Mat_<FT> tmp1, tmp2;
      cv::divide(energy_, sumAn + eps_, tmp1);
      cv::max(1 - dGain_ * acos(tmp1), zeros, tmp1);
      cv::max(energy_ - T_, zeros, tmp2);
      cv::divide(tmp2, energy_ + eps_, tmp2);
      pc_ = weight.mul(tmp1.mul(tmp2));
      pc_done_ = true;
    }

    return pc_;
  }

  /// @brief Get phase congruency value range.
  /// @return [0, 1].
  EnergyRange phaseCongruencyRange() const { return EnergyRange(0, 1); }

  /// @brief Convert threshold percentage to phase congruency value.
  /// @param val Threshold percentage [0, 1].
  /// @return Threshold value.
  inline FT phaseCongruencyThreshold(double val) const { return static_cast<FT>(val); }

  /// @brief Get the name of the detector.
  /// @return "pc_sqf".
  virtual std::string name() const { return "pc_sqf"; }

  /// @brief Get all filter results as a map.
  /// @return Map of result names to FilterData.
  virtual FilterResults results() const {
    FilterResults ret;
    ret["even"] = FilterData(this->even(), this->evenRange());
    ret["oddx"] = FilterData(this->oddx(), this->oddGradRange());
    ret["oddy"] = FilterData(this->oddy(), this->oddGradRange());
    ret["odd"] = FilterData(this->odd(), this->oddRange());
    ret["dir"] = FilterData(this->direction(), this->directionRange());
    ret["energy"] = FilterData(this->energy(), this->energyRange());
    ret["phase"] = FilterData(this->phase(), this->phaseRange());
    ret["pc"] = FilterData(phaseCongruency(), this->phaseCongruencyRange());
    return ret;
  }

  using QuadratureSF<IT, FT, P>::values;
  using QuadratureSF<IT, FT, P>::valuePair;
  using QuadratureSF<IT, FT, P>::value;
  using QuadratureSF<IT, FT, P>::intensityRange;
  using QuadratureSF<IT, FT, P>::even;
  using QuadratureSF<IT, FT, P>::evenRange;
  using QuadratureSF<IT, FT, P>::evenThreshold;
  using QuadratureSF<IT, FT, P>::odd;
  using QuadratureSF<IT, FT, P>::oddRange;
  using QuadratureSF<IT, FT, P>::oddThreshold;
  using QuadratureSF<IT, FT, P>::oddx;
  using QuadratureSF<IT, FT, P>::oddy;
  using QuadratureSF<IT, FT, P>::oddGradRange;
  using QuadratureSF<IT, FT, P>::direction;
  using QuadratureSF<IT, FT, P>::directionRange;
  using QuadratureSF<IT, FT, P>::phase;
  using QuadratureSF<IT, FT, P>::phaseRange;
  using QuadratureSF<IT, FT, P>::normType;
};

/// @brief Phase Congruency with Laplacian using SQF in frequency domain.
///
/// Extends QuadratureSF with scale-derivative filters to compute the
/// Laplacian of phase congruency. This provides improved edge localization
/// through zero-crossing detection.
/// The Laplacian is computed as:
/// L = even * d(odd)/ds - odd * d(even)/ds
/// @tparam IT Input image pixel type.
/// @tparam FT Floating-point type for computations.
/// @tparam P Phase computation policy (default: Polar).
/// @see QuadratureSF Base spherical quadrature filter
/// @see PhaseCongruencyLaplaceI Laplacian interface
template <class IT = uchar, class FT = float, template <typename, typename> class P = Polar>
class PCLSqf : public PhaseCongruencyLaplaceI<FT>, public QuadratureSF<IT, FT, P> {
 public:
  using QuadratureSF<IT, FT, P>::PI2;  ///< 2*PI constant.

  /// @brief Scale-derivative of complex odd filter (frequency domain).
  /// @param u Frequency X coordinate.
  /// @param v Frequency Y coordinate.
  /// @param s Scale parameter.
  /// @param m Scale multiplier.
  /// @return Complex scale-derivative value.
  static inline std::complex<FT> docpfds(FT u, FT v, FT s, FT m) {
    FT a = -PI2 * std::sqrt(u * u + v * v) * s, b = m * std::exp(a * m) - std::exp(a);
    return std::complex<FT>(PI2 * -u * b, PI2 * v * b);
  }

  /// @brief Scale-derivative of even filter (frequency domain).
  /// @param u Frequency X coordinate.
  /// @param v Frequency Y coordinate.
  /// @param s Scale parameter.
  /// @param m Scale multiplier.
  /// @return Scale-derivative value.
  static inline FT dopfds(FT u, FT v, FT s, FT m) {
    FT a = PI2 * std::sqrt(u * u + v * v);
    return a * (m * std::exp(-a * s * m) - std::exp(-a * s));
  }

 private:
  using QuadratureSF<IT, FT, P>::fe_;
  using QuadratureSF<IT, FT, P>::fo_;
  using QuadratureSF<IT, FT, P>::imgf_;

  using QuadratureSF<IT, FT, P>::ox_;
  using QuadratureSF<IT, FT, P>::oy_;
  using QuadratureSF<IT, FT, P>::e_;
  using QuadratureSF<IT, FT, P>::rows_;
  using QuadratureSF<IT, FT, P>::cols_;
  using QuadratureSF<IT, FT, P>::rows_ext_;
  using QuadratureSF<IT, FT, P>::cols_ext_;

  using QuadratureSF<IT, FT, P>::kspacing_;
  using QuadratureSF<IT, FT, P>::scale_;
  using QuadratureSF<IT, FT, P>::muls_;
  using QuadratureSF<IT, FT, P>::evenRange_;
  using QuadratureSF<IT, FT, P>::oddRange_;


  cv::Mat_<FT> dfe_;                ///< @brief Scale-derivative of even filter.
  cv::Mat_<std::complex<FT>> dfo_;  ///< @brief Scale-derivative of odd filter.

  mutable bool plaplace_done_;  ///< @brief Laplacian computed flag.
  mutable cv::Mat_<FT> oxds_;   ///< @brief d(odd_x)/ds.
  mutable cv::Mat_<FT> oyds_;   ///< @brief d(odd_y)/ds.
  mutable cv::Mat_<FT> eds_;    ///< @brief d(even)/ds.
  mutable cv::Mat_<FT> lx_;     ///< @brief Laplacian X component.
  mutable cv::Mat_<FT> ly_;     ///< @brief Laplacian Y component.

  /// @brief Update filter bank for new image size.
  ///
  /// Creates both standard and scale-derivative filters.
  /// @param img Input image (for size).
  /// @param force If true, always rebuild; if false, only if size changed.
  /// @return True if filters were updated, false otherwise.
  virtual bool updateFilter(const cv::Mat& img, bool force = true) {
    // if force is of, only renew if image size has changed. The base constructor sets a size too, but builds only the
    // base's filters: until this class has its own, the size says nothing.
    if (!force && !dfe_.empty() && img.rows == rows_ && img.cols == cols_) return false;

    rows_ = img.rows;
    cols_ = img.cols;
    rows_ext_ = cv::getOptimalDFTSize(img.rows);
    cols_ext_ = cv::getOptimalDFTSize(img.cols);

    fe_ = ifftshift(QuadratureSF<IT, FT, P>::createFilter(rows_ext_, cols_ext_, kspacing_, scale_, muls_,
                                                          QuadratureSF<IT, FT, P>::dopf));
    fo_ = ifftshift(QuadratureSF<IT, FT, P>::createFilterC(rows_ext_, cols_ext_, kspacing_, scale_, muls_,
                                                           QuadratureSF<IT, FT, P>::docpf));
    dfe_ = ifftshift(QuadratureSF<IT, FT, P>::createFilter(rows_ext_, cols_ext_, kspacing_, scale_, muls_, dopfds));
    dfo_ = ifftshift(QuadratureSF<IT, FT, P>::createFilterC(rows_ext_, cols_ext_, kspacing_, scale_, muls_, docpfds));
    return true;
  }


 public:
  /// @brief Input image type.
  typedef IT img_type;
  /// @brief Gradient type.
  typedef FT grad_type;
  /// @brief Magnitude type.
  typedef FT mag_type;
  /// @brief Energy type.
  typedef FT energy_type;
  /// @brief Direction type.
  typedef FT dir_type;
  /// @brief Phase type.
  typedef FT phase_type;

  /// @brief Intensity value range.
  typedef Range<IT> IntensityRange;
  /// @brief Gradient value range.
  typedef Range<FT> GradientRange;
  /// @brief Magnitude value range.
  typedef Range<FT> MagnitudeRange;
  /// @brief Energy value range.
  typedef Range<FT> EnergyRange;
  /// @brief Direction value range.
  typedef Range<FT> DirectionRange;
  /// @brief Phase value range.
  typedef Range<FT> PhaseRange;

  /// @brief Construct Phase Congruency Laplacian detector (frequency domain).
  /// @param scale Base filter scale (default: 1).
  /// @param muls Scale multiplier (default: 2).
  /// @param kernel_spacing Kernel sampling spacing (default: 1).
  /// @param int_lower Minimum input intensity.
  /// @param int_upper Maximum input intensity.
  PCLSqf(FT scale = 1,
         FT muls = 2,
         FT kernel_spacing = 1,
         IT int_lower = std::numeric_limits<IT>::lowest(),
         IT int_upper = std::numeric_limits<IT>::max())
      : QuadratureSF<IT, FT, P>(scale, muls, kernel_spacing, int_lower, int_upper),
        dfe_(),
        dfo_(),
        plaplace_done_(false),
        oxds_(),
        oyds_(),
        eds_(),
        lx_(),
        ly_() {}

  /// @brief Construct with scale-space parameters.
  /// @param scale Base scale.
  /// @param l Scale ratio (lambda).
  /// @param k Scale index.
  /// @param kernel_spacing Kernel sampling spacing.
  /// @param int_lower Minimum input intensity.
  /// @param int_upper Maximum input intensity.
  PCLSqf(FT scale,
         FT l,
         int k,
         FT kernel_spacing,
         IT int_lower = std::numeric_limits<IT>::lowest(),
         IT int_upper = std::numeric_limits<IT>::max())
      : QuadratureSF<IT, FT, P>(scale, l, k, kernel_spacing, int_lower, int_upper),
        dfe_(),
        dfo_(),
        plaplace_done_(false),
        oxds_(),
        oyds_(),
        eds_(),
        lx_(),
        ly_() {}

  /// @brief Construct from name-value parameter list.
  /// @param options Vector of parameter name-value pairs.
  /// @param int_lower Minimum input intensity.
  /// @param int_upper Maximum input intensity.
  PCLSqf(const ValueManager::NameValueVector& options,
         img_type int_lower = std::numeric_limits<img_type>::lowest(),
         img_type int_upper = std::numeric_limits<img_type>::max())
      : QuadratureSF<IT, FT, P>(options, int_lower, int_upper),
        dfe_(),
        dfo_(),
        plaplace_done_(false),
        oxds_(),
        oyds_(),
        eds_(),
        lx_(),
        ly_() {}

  /// @brief Construct from initializer list of parameters.
  /// @param options Initializer list of parameter name-value pairs.
  /// @param int_lower Minimum input intensity.
  /// @param int_upper Maximum input intensity.
  PCLSqf(ValueManager::InitializerList options,
         img_type int_lower = std::numeric_limits<img_type>::lowest(),
         img_type int_upper = std::numeric_limits<img_type>::max())
      : QuadratureSF<IT, FT, P>(options, int_lower, int_upper),
        dfe_(),
        dfo_(),
        plaplace_done_(false),
        oxds_(),
        oyds_(),
        eds_(),
        lx_(),
        ly_() {}

  /// @brief Process an image.
  /// @param[in] img Input image.
  virtual void process(const cv::Mat& img) {
    plaplace_done_ = false;
    QuadratureSF<IT, FT, P>::process(img);
  }

  /// @brief Get X and Y components of phase congruency Laplacian.
  ///
  /// Computes L = even * d(odd)/ds - odd * d(even)/ds
  /// @param[out] pdsx Laplacian X component.
  /// @param[out] pdsy Laplacian Y component.
  void pcLaplace(cv::Mat& pdsx, cv::Mat& pdsy) const {
    if (!plaplace_done_) {
      even();
      odd();
      eds_ = real(ifft2(multiply(imgf_, dfe_)));
      cv::Mat_<std::complex<FT>> tmp = ifft2(multiply(imgf_, dfo_));

      if (cols_ < cols_ext_ || rows_ < rows_ext_) {
        tmp.adjustROI(0, rows_ - rows_ext_, 0, cols_ - cols_ext_);
        eds_.adjustROI(0, rows_ - rows_ext_, 0, cols_ - cols_ext_);
      }

      splitT(tmp, oyds_, oxds_);
      lx_ = e_.mul(oxds_) - ox_.mul(eds_);
      ly_ = e_.mul(oyds_) - oy_.mul(eds_);
      plaplace_done_ = true;
    }
    /*showMat("fe", fftshift(fe_));
    showMat("fox", fftshift(imag(fo_)));
    showMat("foy", fftshift(real(fo_)));
    showMat("dfe", fftshift(dfe_));
    showMat("dfox", fftshift(imag(dfo_)));
    showMat("dfoy", fftshift(real(dfo_)));
    showMat("gxf", abs(ox_));
    showMat("gyf", abs(oy_));*/
    // showMat("ef", e_);
    // showMat("magf", magnitude());
    // showMat("energyf", energy());
    /*showMat("edsf", abs(eds_));
    showMat("gxdsf", abs(oxds_));
    showMat("gydsf", abs(oyds_));
    showMat("lxf", abs(lx_));
    showMat("lyf", abs(ly_));
    cv::Mat tmp;
    P<FT, FT>::magnitude(lx_, ly_, tmp);
    showMat("lf", tmp);
    cv::waitKey();*/
    pdsx = lx_;
    pdsy = ly_;
  }

  /// @brief Get phase congruency Laplacian magnitude.
  /// @return sqrt(pclx^2 + pcly^2).
  inline cv::Mat pclMag() const {
    cv::Mat tmp;
    P<FT, FT>::magnitude(this->pclx(), this->pcly(), tmp);
    return tmp;
  }

  /// @brief Get Laplacian value range.
  /// @return Valid range for Laplacian values.
  EnergyRange pcLaplaceRange() const {
    FT val = evenRange_.upper * evenRange_.upper + oddRange_.upper * oddRange_.upper;
    return EnergyRange(-val, val);
  }

  /// @brief Convert threshold percentage to Laplacian value.
  /// @param val Threshold percentage [0, 1].
  /// @return Threshold value.
  inline FT pcLaplaceThreshold(double val) const { return static_cast<FT>(pcLaplaceRange().size() * val * val); }

  /// @brief Get all filter results as a map.
  /// @return Map of result names to FilterData.
  virtual FilterResults results() const {
    FilterResults ret;
    ret["even"] = FilterData(this->even(), this->evenRange());
    ret["oddx"] = FilterData(this->oddx(), this->oddGradRange());
    ret["oddy"] = FilterData(this->oddy(), this->oddGradRange());
    ret["odd"] = FilterData(this->odd(), this->oddRange());
    ret["dir"] = FilterData(this->direction(), this->directionRange());
    ret["energy"] = FilterData(this->energy(), this->energyRange());
    ret["phase"] = FilterData(this->phase(), this->phaseRange());
    ret["pclx"] = FilterData(this->pclx(), this->pcLaplaceRange());
    ret["pcly"] = FilterData(this->pcly(), this->pcLaplaceRange());
    ret["pclmag"] = FilterData(this->pclMag(), this->pcLaplaceRange());
    return ret;
  }

  /// @brief Get the name of the detector.
  /// @return "pcl_sqf".
  virtual std::string name() const { return "pcl_sqf"; }

  /// @brief Get intensity value range.
  /// @return Valid intensity range.
  virtual IntensityRange intensityRange() const { return QuadratureSF<IT, FT, P>::intensityRange(); }

  using QuadratureSF<IT, FT, P>::values;
  using QuadratureSF<IT, FT, P>::valuePair;
  using QuadratureSF<IT, FT, P>::value;
  using QuadratureSF<IT, FT, P>::intensityRange;
  using QuadratureSF<IT, FT, P>::even;
  using QuadratureSF<IT, FT, P>::evenRange;
  using QuadratureSF<IT, FT, P>::evenThreshold;
  using QuadratureSF<IT, FT, P>::odd;
  using QuadratureSF<IT, FT, P>::oddRange;
  using QuadratureSF<IT, FT, P>::oddThreshold;
  using QuadratureSF<IT, FT, P>::oddx;
  using QuadratureSF<IT, FT, P>::oddy;
  using QuadratureSF<IT, FT, P>::oddGradRange;
  using QuadratureSF<IT, FT, P>::direction;
  using QuadratureSF<IT, FT, P>::directionRange;
  using QuadratureSF<IT, FT, P>::phase;
  using QuadratureSF<IT, FT, P>::phaseRange;
  using QuadratureSF<IT, FT, P>::normType;
};

/// @brief Phase Congruency with Laplacian using SQF in spatial domain.
///
/// Implements phase congruency Laplacian computation using difference of
/// Poisson (DoP) kernels with 2D convolution in the spatial domain.
/// Provides the same functionality as PCLSqf but with spatial domain
/// processing that may be more efficient for small kernels.
/// The Laplacian is computed as:
/// L = even * d(odd)/ds - odd * d(even)/ds
/// @tparam IT Input image pixel type.
/// @tparam GT Gradient output type.
/// @tparam FT Floating-point type for computations.
/// @tparam P Phase computation policy (default: Polar).
/// @see QuadratureS Base spatial quadrature filter
/// @see PhaseCongruencyLaplaceI Laplacian interface
/// @see PCLSqf Frequency domain variant
template <class IT = uchar, class GT = float, class FT = float, template <typename, typename> class P = Polar>
class PCLSq : public PhaseCongruencyLaplaceI<FT>, public QuadratureS<IT, GT, FT, P> {
 public:
  using QuadratureS<IT, GT, FT, P>::createFilter;  ///< Filter creation function.

  /// @brief Scale-derivative of complex odd filter (spatial domain).
  /// @param x Spatial X coordinate.
  /// @param y Spatial Y coordinate.
  /// @param s Scale parameter.
  /// @param m Scale multiplier.
  /// @return Scale-derivative value.
  static inline FT docpds(FT x, FT y, FT s, FT m) {
    FT a = (s * s + x * x + y * y), b = (m * m * s * s + x * x + y * y);
    return (3 * m * m * s * x) / (2 * static_cast<FT>(CV_PI) * std::sqrt(b * b * b * b * b)) -
           (3 * s * x) / (2 * static_cast<FT>(CV_PI) * std::sqrt(a * a * a * a * a));
  }

  /// @brief Scale-derivative of even filter (spatial domain).
  /// @param x Spatial X coordinate.
  /// @param y Spatial Y coordinate.
  /// @param s Scale parameter.
  /// @param m Scale multiplier.
  /// @return Scale-derivative value.
  static inline FT dopds(FT x, FT y, FT s, FT m) {
    FT a = (s * s + x * x + y * y), b = (m * m * s * s + x * x + y * y);
    return 1 / (2 * static_cast<FT>(CV_PI) * std::sqrt(a * a * a)) -
           (3 * s * s) / (2 * static_cast<FT>(CV_PI) * std::sqrt(a * a * a * a * a)) -
           m / (2 * static_cast<FT>(CV_PI) * std::sqrt(b * b * b)) +
           (3 * m * m * m * s * s) / (2 * static_cast<FT>(CV_PI) * std::sqrt(b * b * b * b * b));
  }

 private:
  cv::Mat_<FT> koxds_;  ///< @brief Scale-derivative kernel for odd X.
  cv::Mat_<FT> koyds_;  ///< @brief Scale-derivative kernel for odd Y.
  cv::Mat_<FT> keds_;   ///< @brief Scale-derivative kernel for even.

  mutable bool plaplace_done_;  ///< @brief Laplacian computed flag.
  mutable cv::Mat_<FT> oxds_;   ///< @brief d(odd_x)/ds.
  mutable cv::Mat_<FT> oyds_;   ///< @brief d(odd_y)/ds.
  mutable cv::Mat_<FT> eds_;    ///< @brief d(even)/ds.
  mutable cv::Mat_<FT> lx_;     ///< @brief Laplacian X component.
  mutable cv::Mat_<FT> ly_;     ///< @brief Laplacian Y component.

  using QuadratureS<IT, GT, FT, P>::img_;

  using QuadratureS<IT, GT, FT, P>::ox_;
  using QuadratureS<IT, GT, FT, P>::oy_;
  using QuadratureS<IT, GT, FT, P>::e_;


  using QuadratureS<IT, GT, FT, P>::kspacing_;
  using QuadratureS<IT, GT, FT, P>::scale_;
  using QuadratureS<IT, GT, FT, P>::kscale_;
  using QuadratureS<IT, GT, FT, P>::ksize_;
  using QuadratureS<IT, GT, FT, P>::muls_;

  using QuadratureS<IT, GT, FT, P>::evenRange_;
  using QuadratureS<IT, GT, FT, P>::anchor;

  /// @brief Create convolution kernels including scale derivatives.
  virtual void create_kernels() {
    plaplace_done_ = false;
    QuadratureS<IT, GT, FT, P>::create_kernels();
    koxds_ = createFilter(ksize_, kspacing_, scale_, muls_, docpds) * kscale_;
    keds_ = createFilter(ksize_, kspacing_, scale_, muls_, dopds) * kscale_;

    if (cv::DataType<GT>::type != cv::DataType<FT>::type) {
      koxds_.convertTo(koxds_, cv::DataType<GT>::type);
      keds_.convertTo(keds_, cv::DataType<GT>::type);
    }

    // zero dc
#ifndef DISABLE_DC_ZERO_FIX
    keds_ -= cv::sum(keds_)[0] / (ksize_ * ksize_);
#endif

    koyds_ = koxds_.t();
  }


 public:
  /// @brief Input image type.
  typedef IT img_type;
  /// @brief Gradient type.
  typedef GT grad_type;
  /// @brief Magnitude type.
  typedef FT mag_type;
  /// @brief Energy type.
  typedef FT energy_type;
  /// @brief Direction type.
  typedef FT dir_type;
  /// @brief Phase type.
  typedef FT phase_type;

  /// @brief Intensity value range.
  typedef Range<IT> IntensityRange;
  /// @brief Gradient value range.
  typedef Range<GT> GradientRange;
  /// @brief Magnitude value range.
  typedef Range<FT> MagnitudeRange;
  /// @brief Energy value range.
  typedef Range<FT> EnergyRange;
  /// @brief Direction value range.
  typedef Range<FT> DirectionRange;
  /// @brief Phase value range.
  typedef Range<FT> PhaseRange;

  /// @brief Construct Phase Congruency Laplacian detector (spatial domain).
  /// @param scale Base filter scale (default: 1).
  /// @param muls Scale multiplier (default: 2).
  /// @param kernel_size Kernel size in pixels (default: 5).
  /// @param kernel_spacing Kernel sampling spacing (default: 1).
  /// @param kernel_scale Output scaling factor (default: 1).
  /// @param int_lower Minimum input intensity.
  /// @param int_upper Maximum input intensity.
  PCLSq(FT scale = 1,
        FT muls = 2,
        int kernel_size = 5,
        FT kernel_spacing = 1,
        FT kernel_scale = 1,
        IT int_lower = std::numeric_limits<IT>::lowest(),
        IT int_upper = std::numeric_limits<IT>::max())
      : QuadratureS<IT, GT, FT, P>(scale, muls, kernel_size, kernel_spacing, kernel_scale, int_lower, int_upper),
        koxds_(),
        koyds_(),
        keds_(),
        plaplace_done_(false),
        oxds_(),
        oyds_(),
        eds_(),
        lx_(),
        ly_() {
    PCLSq::create_kernels();
  }

  /// @brief Construct with scale-space parameters.
  /// @param scale Base scale.
  /// @param l Scale ratio (lambda).
  /// @param k Scale index.
  /// @param kernel_size Kernel size in pixels.
  /// @param kernel_spacing Kernel sampling spacing.
  /// @param kernel_scale Output scaling factor.
  /// @param int_lower Minimum input intensity.
  /// @param int_upper Maximum input intensity.
  PCLSq(FT scale,
        FT l,
        int k,
        int kernel_size = 5,
        FT kernel_spacing = 1,
        FT kernel_scale = 1,
        IT int_lower = std::numeric_limits<IT>::lowest(),
        IT int_upper = std::numeric_limits<IT>::max())
      : QuadratureS<IT, GT, FT, P>(scale, l, k, kernel_size, kernel_spacing, kernel_scale, int_lower, int_upper),
        koxds_(),
        koyds_(),
        keds_(),
        plaplace_done_(false),
        oxds_(),
        oyds_(),
        eds_(),
        lx_(),
        ly_() {
    PCLSq::create_kernels();
  }

  /// @brief Construct from name-value parameter list.
  /// @param options Vector of parameter name-value pairs.
  /// @param int_lower Minimum input intensity.
  /// @param int_upper Maximum input intensity.
  PCLSq(const ValueManager::NameValueVector& options,
        img_type int_lower = std::numeric_limits<img_type>::lowest(),
        img_type int_upper = std::numeric_limits<img_type>::max())
      : QuadratureS<IT, GT, FT, P>(options, int_lower, int_upper),
        koxds_(),
        koyds_(),
        keds_(),
        plaplace_done_(false),
        oxds_(),
        oyds_(),
        eds_(),
        lx_(),
        ly_() {
    PCLSq::create_kernels();
  }

  /// @brief Construct from initializer list of parameters.
  /// @param options Initializer list of parameter name-value pairs.
  /// @param int_lower Minimum input intensity.
  /// @param int_upper Maximum input intensity.
  PCLSq(ValueManager::InitializerList options,
        img_type int_lower = std::numeric_limits<img_type>::lowest(),
        img_type int_upper = std::numeric_limits<img_type>::max())
      : QuadratureS<IT, GT, FT, P>(options, int_lower, int_upper),
        koxds_(),
        koyds_(),
        keds_(),
        plaplace_done_(false),
        oxds_(),
        oyds_(),
        eds_(),
        lx_(),
        ly_() {
    PCLSq::create_kernels();
  }

  /// @brief Process an image.
  /// @param[in] img Input image.
  virtual void process(const cv::Mat& img) {
    plaplace_done_ = false;
    QuadratureS<IT, GT, FT, P>::process(img);
  }

  /// @brief Get X and Y components of phase congruency Laplacian.
  ///
  /// Computes L = even * d(odd)/ds - odd * d(even)/ds
  /// using spatial convolution.
  /// @param[out] pdsx Laplacian X component.
  /// @param[out] pdsy Laplacian Y component.
  void pcLaplace(cv::Mat& pdsx, cv::Mat& pdsy) const {
    if (!plaplace_done_) {
      even();
      cv::filter2D(img_, oxds_, cv::DataType<GT>::type, koxds_, anchor, 0, cv::BORDER_REFLECT_101);
      cv::filter2D(img_, oyds_, cv::DataType<GT>::type, koyds_, anchor, 0, cv::BORDER_REFLECT_101);
      cv::filter2D(img_, eds_, cv::DataType<GT>::type, keds_, anchor, 0, cv::BORDER_REFLECT_101);
      lx_ = e_.mul(oxds_) - ox_.mul(eds_);
      ly_ = e_.mul(oyds_) - oy_.mul(eds_);
      plaplace_done_ = true;
    }

    /*showMat("gx", abs(gx_));
    showMat("gy", abs(gy_));*/
    // showMat("e", e_);
    // showMat("mag", magnitude());
    // showMat("energy", energy());
    /*showMat("eds", abs(eds_));
    showMat("gxds", abs(oxds_));
    showMat("gyds", abs(oyds_));
    showMat("lx", abs(lx_));
    showMat("ly", abs(ly_));
    cv::Mat tmp;
    P<FT, FT>::magnitude(lx_, ly_, tmp);
    showMat("l", tmp);
    cv::waitKey();*/
    pdsx = lx_;
    pdsy = ly_;
  }

  /// @brief Get phase congruency Laplacian magnitude.
  /// @return sqrt(pclx^2 + pcly^2).
  inline cv::Mat pclMag() const {
    cv::Mat tmp;
    P<FT, FT>::magnitude(this->pclx(), this->pcly(), tmp);
    return tmp;
  }

  /// @brief Get Laplacian value range.
  /// @return Valid range for Laplacian values.
  EnergyRange pcLaplaceRange() const {
    FT val = evenRange_.upper * evenRange_.upper + oddRange().upper * oddRange().upper;
    return EnergyRange(-val, val);
  }

  /// @brief Convert threshold percentage to Laplacian value.
  /// @param val Threshold percentage [0, 1].
  /// @return Threshold value.
  inline FT pcLaplaceThreshold(double val) const { return static_cast<FT>(pcLaplaceRange().size() * val * val); }

  /// @brief Get all filter results as a map.
  /// @return Map of result names to FilterData.
  virtual FilterResults results() const {
    FilterResults ret;
    ret["even"] = FilterData(this->even(), this->evenRange());
    ret["oddx"] = FilterData(this->oddx(), this->oddGradRange());
    ret["oddy"] = FilterData(this->oddy(), this->oddGradRange());
    ret["odd"] = FilterData(this->odd(), this->oddRange());
    ret["dir"] = FilterData(this->direction(), this->directionRange());
    ret["energy"] = FilterData(this->energy(), this->energyRange());
    ret["phase"] = FilterData(this->phase(), this->phaseRange());
    ret["pclx"] = FilterData(this->pclx(), this->pcLaplaceRange());
    ret["pcly"] = FilterData(this->pcly(), this->pcLaplaceRange());
    ret["pclmag"] = FilterData(this->pclMag(), this->pcLaplaceRange());
    return ret;
  }

  /// @brief Get the name of the detector.
  /// @return "pcl_sq".
  virtual std::string name() const { return "pcl_sq"; }

  /// @brief Get intensity value range.
  /// @return Valid intensity range.
  virtual IntensityRange intensityRange() const { return QuadratureS<IT, GT, FT, P>::intensityRange(); }

  using QuadratureS<IT, GT, FT, P>::values;
  using QuadratureS<IT, GT, FT, P>::valuePair;
  using QuadratureS<IT, GT, FT, P>::value;
  using QuadratureS<IT, GT, FT, P>::intensityRange;
  using QuadratureS<IT, GT, FT, P>::even;
  using QuadratureS<IT, GT, FT, P>::evenRange;
  using QuadratureS<IT, GT, FT, P>::evenThreshold;
  using QuadratureS<IT, GT, FT, P>::odd;
  using QuadratureS<IT, GT, FT, P>::oddRange;
  using QuadratureS<IT, GT, FT, P>::oddThreshold;
  using QuadratureS<IT, GT, FT, P>::oddx;
  using QuadratureS<IT, GT, FT, P>::oddy;
  using QuadratureS<IT, GT, FT, P>::oddGradRange;
  using QuadratureS<IT, GT, FT, P>::direction;
  using QuadratureS<IT, GT, FT, P>::directionRange;
  using QuadratureS<IT, GT, FT, P>::phase;
  using QuadratureS<IT, GT, FT, P>::phaseRange;
  using QuadratureS<IT, GT, FT, P>::normType;
};

}  // namespace lsfm
