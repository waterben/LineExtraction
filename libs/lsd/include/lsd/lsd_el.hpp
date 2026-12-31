//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file lsd_el.hpp
/// @brief Advanced line segment detector combining edge linking with NFA validation.

#pragma once

#include <edge/edge_linking.hpp>
#include <edge/edge_source.hpp>
#include <edge/fit.hpp>
#include <edge/nfa.hpp>
#include <edge/spe.hpp>
#include <edge/split.hpp>
#include <imgproc/derivative_gradient.hpp>
#include <lsd/lsd_base.hpp>

#include <string>

namespace lsfm {

/// @brief Flag to enable NFA-based validation in EL detector.
static const int EL_USE_NFA = 1;

/// @brief Flag to use precise sub-pixel estimation with direction map.
/// It changes nothing with the default estimator of the support points (PixelEstimator), which gives whole pixels:
/// the detector needs a SubPixelEstimator as SPE and floating-point support points.
static const int EL_USE_PRECISE_SPE = 2;

/// @brief Advanced line segment detector combining edge linking with NFA validation.
/// This detector provides maximum flexibility through template parameters,
/// allowing customization of edge detection, linking, validation, and fitting strategies.
///
/// **Key Features:**
/// - Sophisticated edge linking algorithm
/// - NFA-based statistical validation
/// - Sub-pixel position estimation
/// - Configurable line fitting strategies
/// - Ramer-Douglas-Peucker line simplification
///
/// **Template Parameters:**
/// - FT: Floating-point type (float, double)
/// - LPT: Line point template
/// - PT: Point type for internal calculations
/// - ESOURCE: Edge source and NMS strategy
/// - EDGE: Edge linking algorithm
/// - NFA: NFA computation strategy
/// - SPE: Sub-pixel estimation
/// - SPLIT: Line splitting algorithm
/// - FIT: Line fitting method
///
/// @tparam FT Floating-point type
/// @tparam LPT Line point template
/// @tparam PT Point type
/// @tparam ESOURCE Edge source with NMS
/// @tparam EDGE Edge linking algorithm
/// @tparam NFA NFA validation
/// @tparam SPE Sub-pixel estimator
/// @tparam SPLIT Line splitting strategy
/// @tparam FIT Line fitting method
template <class FT,
          template <class> class LPT = Vec2,
          class PT = LPT<int>,
          class ESOURCE = EdgeSourceGRAD<DerivativeGradient<uchar, short, int, FT, SobelDerivative, QuadraticMagnitude>,
                                         NonMaximaSuppression<short, int, FT>>,
          class EDGE = EsdLinking<int, ESOURCE::NUM_DIR>,
          class NFA = NfaBinom<short, FT, index_type>,
          class SPE = PixelEstimator<FT, PT>,
          class SPLIT = RamerSplit<FT, PT>,
          class FIT = FitLine<EigenFit<FT, PT>>>
class LsdEL : public LsdExt<FT, LPT, PT> {
  ESOURCE esource_{};
  EDGE edge_{};
  SPLIT split_{};
  FIT fit_{};
  NFA nfa_{};
  int flags_{};

  typename LsdExt<FT, LPT, PT>::PointVector points_{};
  EdgeSegmentVector segments_{};

  mutable typename LsdBase<FT, LPT>::ImageData imageData_{};

  void init() {
    this->addManager(esource_);
    this->addManager(edge_);
    this->addManager(split_);
    this->addManager(fit_);
    this->addManager(nfa_);

    this->add(
        "line_flags",
        std::bind(&LsdEL<FT, LPT, PT, ESOURCE, EDGE, NFA, SPE, SPLIT, FIT>::valueFlags, this, std::placeholders::_1),
        "Flags for line detector: 0 - none, 1 - use nfa, 2 - use precise sub pixel estimation.");
  }

  virtual void clearData() final {
    LsdBase<FT, LPT>::clearData();
    imageData_.clear();
  }

  static DataDescriptor describeData() {
    DataDescriptor dsc{
        {"gx", "Gradient in x direction"},
        {"gy", "Gradient in y direction"},
        {"dir", "Gradient direction"},
        {"mag", "Gradient magnitude"},
        {"edge_map", "Edge map, indicating if pixel is on edge or not (also giving direction 0-7)"},
    };
    if constexpr (requires(const ESOURCE& source) { source.responseFilter().phase(); }) {
      dsc.push_back({"even", "Even response of the quadrature filter"});
      dsc.push_back({"odd", "Magnitude of the odd response of the quadrature filter"});
      dsc.push_back({"energy", "Local energy, from the even and the odd response"});
      dsc.push_back({"phase", "Local phase in radians, atan2(even, odd)"});
    }
    return dsc;
  }

  using LsdBase<FT, LPT>::endPoints_;
  using LsdBase<FT, LPT>::lineSegments_;

 public:
  /// @brief Floating-point type.
  typedef FT float_type;
  /// @brief Line point type.
  typedef LPT<FT> line_point;
  /// @brief Support point type.
  typedef PT point_type;

  /// @brief Line type.
  typedef typename LsdBase<FT, LPT>::Line Line;
  /// @brief Vector of lines.
  typedef typename LsdBase<FT, LPT>::LineVector LineVector;
  /// @brief Line segment type.
  typedef typename LsdBase<FT, LPT>::LineSegment LineSegment;
  /// @brief Vector of line segments.
  typedef typename LsdBase<FT, LPT>::LineSegmentVector LineSegmentVector;
  /// @brief Image data type.
  typedef typename LsdBase<FT, LPT>::ImageData ImageData;
  /// @brief Vector of support points.
  typedef typename LsdExt<FT, LPT, PT>::PointVector PointVector;

  /// @brief Create an EL (Edge Linking) detector with specified parameters.
  /// @param th_low Lower gradient threshold (normalized, 0-1)
  /// @param th_high Upper gradient threshold (normalized, 0-1)
  /// @param min_pix Minimum supporting pixels
  /// @param dist Line splitting distance threshold
  /// @param min_len Minimum line segment length
  /// @param log_eps NFA detection threshold (logarithmic)
  /// @param flags Detection flags (EL_USE_NFA, EL_USE_PRECISE_SPE)
  LsdEL(FT th_low = static_cast<FT>(0.004),
        FT th_high = static_cast<FT>(0.012),
        int min_pix = 10,
        FT dist = 2,
        int min_len = 5,
        FT log_eps = 0,
        int flags = 0)
      : esource_({NV("nms_th_low", th_low), NV("nms_th_high", th_high)}),
        edge_(min_pix),
        split_(dist, min_len),
        nfa_(log_eps),
        flags_(flags) {
    init();
  }

  /// @brief Create detector from initializer list.
  /// @param options Initializer list with parameter name/value pairs
  LsdEL(ValueManager::InitializerList options) {
    init();
    this->value(options);
  }

  /// @brief Create detector from parameter vector.
  /// @param options Vector with parameter name/value pairs
  LsdEL(ValueManager::NameValueVector options) {
    init();
    this->value(options);
  }

  /// @brief Get/set flags via ValueManager interface.
  /// @param f New flags value (optional)
  /// @return Current or updated flags
  Value valueFlags(const Value& f = Value::NAV()) {
    if (f.type()) flags(f.getInt());
    return flags_;
  }

  /// @brief Get current detection flags.
  /// @return Flags bitmask (EL_USE_NFA, EL_USE_PRECISE_SPE)
  int flags() const { return flags_; }

  /// @brief Set detection flags.
  /// @param f Flags bitmask (0 = none, EL_USE_NFA = enable NFA, EL_USE_PRECISE_SPE = use precise SPE)
  void flags(int f) { flags_ = f; }

  using LsdBase<FT, LPT>::detect;
  using LsdBase<FT, LPT>::lines;
  using LsdBase<FT, LPT>::lineSegments;
  using LsdBase<FT, LPT>::endPoints;
  using LsdBase<FT, LPT>::imageDataDescriptor;
  using LsdBase<FT, LPT>::imageData;

  /// @brief Detect line segments using edge linking algorithm.
  /// @param image Input image (8-bit single-channel or will be converted)
  virtual void detect(const cv::Mat& image) final {
    clearData();

    esource_.process(image);
    edge_.detect(esource_);
    if (flags_ & EL_USE_PRECISE_SPE)
      SPE::convertDir(edge_.points(), points_, esource_.magnitude(), esource_.direction());
    else
      SPE::convert(edge_.points(), points_, esource_.magnitude(), esource_.directionMap());

    split_.setup(esource_);
    if (flags_ & EL_USE_NFA) {
      nfa_.update(esource_);
      EdgeSegmentVector tmpSeg;
      std::vector<FT> tmpNfa;
      nfa_.eval(edge_, tmpSeg, tmpNfa);
      split_.apply(tmpSeg, points_, segments_);
    } else {
      split_.apply(edge_.segments(), points_, segments_);
    }

    lineSegments_.reserve(segments_.size());
    for_each(segments_.begin(), segments_.end(), [this](const EdgeSegment& seg) {
      Line l;
      fit_.apply(this->points_.data() + seg.begin(), this->points_.data() + seg.end(), l);

      const PT& first = this->points_[seg.first()];
      const PT& last = this->points_[seg.last()];

      // lastx - firstx = dx = -ny = -dx = firstx - lastx
      // lasty - firsty = dy = nx
      //  correct direction of line
      /*int epnx = getY(first) - getY(last);
      int epny = getX(last) - getX(first);
      if (epnx * l.normalX() + epny * l.normalY() < 0)
          l.normalFlip();*/

      lineSegments_.push_back(LineSegment(l, first, last));
    });
  }

  /// @brief Describe the layers imageData() gives.
  /// @return The descriptor.
  virtual const DataDescriptor& imageDataDescriptor() const final {
    static const DataDescriptor dsc = describeData();
    return dsc;
  }

  /// @brief Get a single auxiliary image data layer by name.
  /// Computes only that layer, so asking for another one than "dir" leaves the direction uncomputed.
  /// @param name Name of the data layer, as in imageDataDescriptor()
  /// @return The layer, or an empty Mat for a name the descriptor does not have
  virtual const cv::Mat imageData(const std::string& name) const final {
    if (name == "gx") return esource_.gx();
    if (name == "gy") return esource_.gy();
    if (name == "dir") return esource_.direction();
    if (name == "mag") return esource_.magnitude();
    if (name == "edge_map") return esource_.directionMap();
    // the responses of a quadrature filter
    if constexpr (requires { esource_.responseFilter().phase(); }) {
      if (name == "even") return esource_.responseFilter().even();
      if (name == "odd") return esource_.responseFilter().odd();
      if (name == "energy") return esource_.responseFilter().energy();
      if (name == "phase") return esource_.responseFilter().phase();
    }
    return cv::Mat();
  }

  /// @brief Get every auxiliary image data layer.
  /// @return The layers, in the order of imageDataDescriptor().
  virtual const ImageData& imageData() const final {
    if (imageData_.empty()) {
      for (const DataDescriptorEntry& entry : imageDataDescriptor()) imageData_.push_back(imageData(entry.name));
    }
    return imageData_;
  }

  /// @brief Get edge segments from edge linking.
  /// @return Const reference to edge segment vector
  const EdgeSegmentVector& segments() const { return edge_.segments(); }

  /// @brief Get line support segments (edge segment list).
  /// @return Const reference to line support edge segments
  virtual const EdgeSegmentVector& lineSupportSegments() const final { return segments_; }

  /// @brief Get all support points used in line detection.
  /// @return Const reference to support point vector
  virtual const PointVector& points() const final { return points_; }

  /// @brief Get point indices for edge segments.
  /// @return Const reference to index vector
  virtual const IndexVector& indexes() const final { return edge_.points(); }

  /// @brief Get mutable reference to edge source (gradient computation).
  /// @return Mutable reference to edge source object
  ESOURCE& edgeSource() { return esource_; }

  /// @brief Get const reference to edge source.
  /// @return Const reference to edge source object
  const ESOURCE& edgeSource() const { return esource_; }

  /// @brief Get mutable reference to edge linking algorithm.
  /// @return Mutable reference to edge linking object
  EDGE& edge() { return edge_; }

  /// @brief Get const reference to edge linking algorithm.
  /// @return Const reference to edge linking object
  const EDGE& edge() const { return edge_; }

  /// @brief Get mutable reference to line splitting algorithm.
  /// @return Mutable reference to split object
  SPLIT& split() { return split_; }

  /// @brief Get const reference to line splitting algorithm.
  /// @return Const reference to split object
  const SPLIT& split() const { return split_; }

  /// @brief Get mutable reference to line fitting algorithm.
  /// @return Mutable reference to fit object
  FIT& fit() { return fit_; }

  /// @brief Get const reference to line fitting algorithm.
  /// @return Const reference to fit object
  const FIT& fit() const { return fit_; }

  /// @brief Get mutable reference to NFA validation algorithm.
  /// @return Mutable reference to NFA object
  NFA& nfa() { return nfa_; }

  /// @brief Get const reference to NFA validation algorithm.
  /// @return Const reference to NFA object
  const NFA& nfa() const { return nfa_; }
};

}  // namespace lsfm
