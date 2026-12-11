//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file lsd_cc.hpp
/// @brief Fast connected components line detection algorithm Version 1.3

#pragma once

#include <edge/edge_segment.hpp>
#include <lsd/lsd_cc_base.hpp>


namespace lsfm {

/// @brief Flag: Use complex decision algorithm for near-pixel search in CC.
static const int CC_FIND_NEAR_COMPLEX = 1;
/// @brief Flag: Enable corner rule to split at sharp corners.
static const int CC_CORNER_RULE = 2;
/// @brief Flag: Add thickness pixels (may improve precision but cause more false splits).
static const int CC_ADD_THICK_PIXELS = 4;

/// @brief Line segment detector using connected component analysis (Version 1.3).
/// Detects line segments by linking edge pixels into connected components,
/// then applying recursive splitting and eigenvalue-based line fitting.
///
/// **Key Features:**
/// - Connected component edge linking with 8-directional search
/// - Optional complex near-pixel search for better fork handling
/// - Corner rule for splitting at sharp direction changes
/// - Recursive Ramer-Douglas-Peucker style splitting
/// - Eigenvalue-based line fitting
///
/// @tparam FT Floating-point type (float, double)
/// @tparam LPT Line point template (default Vec2)
/// @tparam PT Point type for support points (default LPT<int>)
/// @tparam GRAD Gradient computation strategy
/// @tparam FIT Line fitting strategy
///
/// @code{cpp}
/// lsfm::LsdCC<float> detector(0.004f, 0.012f, 10, 0, 2.0f, 0);
/// detector.detect(image);
/// const auto& segments = detector.lineSegments();
/// @endcode
template <class FT,
          template <class> class LPT = Vec2,
          class PT = LPT<int>,
          class GRAD = DerivativeGradient<uchar, short, int, FT, SobelDerivative, QuadraticMagnitude>,
          class FIT = FitLine<EigenFit<FT, PT>>>
class LsdCC : public LsdCCBase<FT, LPT, PT, GRAD, FIT> {
  int flags_, min_pix_, max_gap_;
  FT err_dist_;

  void init() {
    this->add("edge_min_pixels", std::bind(&LsdCC<FT, LPT, PT, GRAD, FIT>::valueMinPixel, this, std::placeholders::_1),
              "Minimal number of support pixels for line segment.");
    this->add("edge_max_gap", std::bind(&LsdCC<FT, LPT, PT, GRAD, FIT>::valueMaxGap, this, std::placeholders::_1),
              "Maximum pixel number of gaps.");
    this->add("split_error_distance",
              std::bind(&LsdCC<FT, LPT, PT, GRAD, FIT>::valueDistance, this, std::placeholders::_1),
              "Maximum error distance before line segment is split.");
    this->add("line_flags", std::bind(&LsdCC<FT, LPT, PT, GRAD, FIT>::valueFlags, this, std::placeholders::_1),
              "Flags for line detector: 0 - none, 1 - complex find near, 2 - corner rule, 4 - add thick pixels");
  }

  using LsdCCBase<FT, LPT, PT, GRAD, FIT>::img_;
  using LsdCCBase<FT, LPT, PT, GRAD, FIT>::rows_;
  using LsdCCBase<FT, LPT, PT, GRAD, FIT>::cols_;
  using LsdCCBase<FT, LPT, PT, GRAD, FIT>::size_;
  using LsdCCBase<FT, LPT, PT, GRAD, FIT>::imageData_;
  using LsdCCBase<FT, LPT, PT, GRAD, FIT>::lsmap_;
  using LsdCCBase<FT, LPT, PT, GRAD, FIT>::seeds_;
  using LsdCCBase<FT, LPT, PT, GRAD, FIT>::points_;
  using LsdCCBase<FT, LPT, PT, GRAD, FIT>::emap_;
  using LsdCCBase<FT, LPT, PT, GRAD, FIT>::th_low_;
  using LsdCCBase<FT, LPT, PT, GRAD, FIT>::th_high_;
  using LsdCCBase<FT, LPT, PT, GRAD, FIT>::grad_;
  using LsdCCBase<FT, LPT, PT, GRAD, FIT>::fit_;
  using LsdBase<FT, LPT>::endPoints_;
  using LsdBase<FT, LPT>::lineSegments_;

  using LsdCCBase<FT, LPT, PT, GRAD, FIT>::clearData;

 public:
  typedef FT value_type;                                                        ///< Floating-point value type
  typedef LPT<FT> line_point;                                                   ///< Line point type
  typedef PT point_type;                                                        ///< Support point type
  typedef typename GRAD::mag_type mag_type;                                     ///< Gradient magnitude type
  typedef typename GRAD::grad_type grad_type;                                   ///< Gradient vector component type
  typedef typename LsdCCBase<FT, LPT, PT, GRAD, FIT>::Line Line;                ///< Line type
  typedef typename LsdCCBase<FT, LPT, PT, GRAD, FIT>::LineVector LineVector;    ///< Vector of lines
  typedef typename LsdCCBase<FT, LPT, PT, GRAD, FIT>::LineSegment LineSegment;  ///< Line segment type
  typedef typename LsdCCBase<FT, LPT, PT, GRAD, FIT>::LineSegmentVector LineSegmentVector;  ///< Vector of segments
  typedef typename LsdCCBase<FT, LPT, PT, GRAD, FIT>::PointVector PointVector;              ///< Vector of points

  /// @brief Line data structure storing segment metadata and point references.
  /// Provides iterators and accessors for point ranges belonging to a detected line segment.
  class LineData {
    const PointVector* points_;  ///< Pointer to the global point vector

   public:
    /// @brief Construct line data referencing a range in a point vector.
    /// @param i Segment ID
    /// @param b Start index in the point vector
    /// @param e End index (past-the-end) in the point vector
    /// @param r Whether points should be read in reverse order
    /// @param v Pointer to the global point vector
    LineData(int i = 0, size_t b = 0, size_t e = 0, bool r = false, const PointVector* v = 0)
        : points_(v), id(i), p_beg(b), p_end(e), reverse(r) {}

    int id{};  ///< Segment ID in the line segment map

    size_t p_beg{};  ///< Start position in point list
    size_t p_end{};  ///< End position in point list

    bool reverse{};  ///< Whether supporting points are in reverse order

    // number of supporting points
    //! @brief Get the number of points in this line data.
    //! @return The size of the point range (endpos - begpos).
    inline size_t size() const { return p_end - p_beg; }

    //! @brief Get the starting position in the global point vector.
    //! @return The index of the first point in this line data.
    inline size_t begpos() const { return p_beg; }

    //! @brief Get the ending position in the global point vector.
    //! @return The index past the last point in this line data.
    inline size_t endpos() const { return p_end; }

    //! @brief Get iterator to the first point in this line data.
    //! @return Constant iterator pointing to the beginning of the point range.
    inline typename PointVector::const_iterator begin() const {
      return points_->cbegin() + static_cast<std::ptrdiff_t>(p_beg);
    }

    //! @brief Get iterator to the position past the last point in this line data.
    //! @return Constant iterator pointing to the end of the point range.
    inline typename PointVector::const_iterator end() const {
      return points_->cbegin() + static_cast<std::ptrdiff_t>(p_end);
    }

    //! @brief Get reverse iterator to the first point (from end) in this line data.
    //! @return Constant reverse iterator pointing to the reverse beginning of the point range.
    inline typename PointVector::const_reverse_iterator rbegin() const {
      return PointVector::const_reverse_iterator(end());
    }

    //! @brief Get reverse iterator to the position past the last point (from start) in this line data.
    //! @return Constant reverse iterator pointing to the reverse end of the point range.
    inline typename PointVector::const_reverse_iterator rend() const {
      return PointVector::const_reverse_iterator(begin());
    }

    //! @brief Get the first point in this line data.
    //! @return Constant reference to the first point.
    inline const PT& front() const { return (*points_)[begpos()]; }

    //! @brief Get the last point in this line data.
    //! @return Constant reference to the last point.
    inline const PT& back() const { return (*points_)[endpos() - 1]; }

    //! @brief Get a copy of all points in this line data in original order.
    //! @return A new PointVector containing all points from begin() to end().
    inline PointVector points() const { return PointVector(begin(), end()); }

    //! @brief Get a copy of all points, respecting the reverse flag.
    //! @return A new PointVector with points in forward or reverse order.
    inline PointVector ordered_points() const {
      return reverse ? PointVector(rbegin(), rend()) : PointVector(begin(), end());
    }
  };

  typedef std::vector<LineData> LineDataVector;  ///< Vector of LineData structures

  /// @brief Create a connected component line segment detector.
  /// @param th_low Lower intensity threshold for NMS (normalized, range (0..1], 0.004 ~ 1/255)
  /// @param th_high Upper intensity threshold for NMS (normalized, range (0..1], 0.004 ~ 1/255)
  /// @param min_pix Minimum supporting pixels per segment (range [2..X])
  /// @param max_gap Maximum gap search distance in pixels (range [0..X])
  /// @param err_dist Error distance threshold for segment splitting in pixels (range (0..X])
  /// @param flags Detection flags bitmask:
  ///   - CC_FIND_NEAR_COMPLEX: Use complex near-pixel decision algorithm
  ///   - CC_CORNER_RULE: Enable corner rule for sharp edge splitting
  ///   - CC_ADD_THICK_PIXELS: Add thick line pixels (may improve precision but cause more splits)
  LsdCC(FT th_low = static_cast<FT>(0.004),
        FT th_high = static_cast<FT>(0.012),
        int min_pix = 10,
        int max_gap = 0,
        FT err_dist = 2,
        int flags = 0)
      : LsdCCBase<FT, LPT, PT, GRAD, FIT>(th_low, th_high),
        flags_(flags),
        min_pix_(min_pix),
        max_gap_(max_gap),
        err_dist_(err_dist),
        lineData_(),
        segments_() {
    CV_Assert(max_gap >= 0 && min_pix > 1 && th_high <= 1 && th_high > 0 && th_low <= 1 && th_low > 0 &&
              th_high >= th_low && err_dist > 0);

    init();
  }

  /// @brief Create detector from an initializer list of parameter name/value pairs.
  /// @param options Initializer list with parameter name/value pairs
  LsdCC(ValueManager::InitializerList options)
      : flags_(0), min_pix_(10), max_gap_(0), err_dist_(2), lineData_(), segments_() {
    init();
    this->value(options);
  }

  /// @brief Create detector from a vector of parameter name/value pairs.
  /// @param options Vector with parameter name/value pairs
  LsdCC(const ValueManager::NameValueVector& options)
      : flags_(0), min_pix_(10), max_gap_(0), err_dist_(2), lineData_(), segments_() {
    init();
    this->value(options);
  }

  /// @brief Copy constructor.
  /// @param rhs Source detector to copy parameters from
  LsdCC(const LsdCC& rhs)
      : LsdCCBase<FT, LPT, PT, GRAD, FIT>(rhs.th_low_, rhs.th_high_),
        flags_(rhs.flags_),
        min_pix_(rhs.min_pix_),
        max_gap_(rhs.max_gap_),
        err_dist_(rhs.err_dist_),
        lineData_(),
        segments_() {
    CV_Assert(max_gap_ >= 0 && min_pix_ > 1 && th_high_ <= 1 && th_high_ > 0 && th_low_ <= 1 && th_low_ > 0 &&
              th_high_ >= th_low_ && err_dist_ > 0);

    init();
  }

  //! @brief Get or set the minimum number of supporting pixels for line segment detection.
  //! @param mp The new minimum pixels value, or Value::NAV() to only query.
  //! @return The current minimum pixels value.
  Value valueMinPixel(const Value& mp = Value::NAV()) {
    if (mp.type()) minPixels(mp.getInt());
    return min_pix_;
  }

  //! @brief Get the minimum number of supporting pixels for line segment detection.
  //! @return The current minimum pixels value. Typical range [5..20].
  int minPixels() const { return min_pix_; }

  //! @brief Set the minimum number of supporting pixels for line segment detection.
  //! @param mp The new minimum pixels value. Must be > 1. Typical range [5..20].
  void minPixels(int mp) { min_pix_ = mp; }

  //! @brief Get or set the maximum gap search distance for connecting nearby pixels.
  //! @param mg The new maximum gap value, or Value::NAV() to only query.
  //! @return The current maximum gap value.
  Value valueMaxGap(const Value& mg = Value::NAV()) {
    if (mg.type()) maxGap(mg.getInt());
    return max_gap_;
  }

  //! @brief Get the maximum gap search distance for connecting nearby pixels.
  //! @return The current maximum gap value. Typical range [0..X].
  int maxGap() const { return max_gap_; }

  //! @brief Set the maximum gap search distance for connecting nearby pixels.
  //! @param mg The new maximum gap value. Must be >= 0. Typical range [0..X].
  void maxGap(int mg) { max_gap_ = mg; }

  //! @brief Get or set the error distance threshold for segment splitting.
  //! @param d The new distance value in pixels, or Value::NAV() to only query.
  //! @return The current error distance value.
  Value valueDistance(const Value& d = Value::NAV()) {
    if (d.type()) distance(d.get<FT>());
    return err_dist_;
  }

  //! @brief Get the error distance threshold for segment splitting.
  //! @return The current error distance value. Distance in pixels. Typical range > 0.
  FT distance() const { return err_dist_; }

  //! @brief Set the error distance threshold for segment splitting.
  //! @param d The new error distance value in pixels. Must be > 0.
  void distance(FT d) { err_dist_ = d; }

  //! @brief Get or set the detection flags controlling algorithm behavior.
  //! @param f The new flags value, or Value::NAV() to only query.
  //! @return The current flags value.
  //! Supported flags:
  //! - CC_FIND_NEAR_COMPLEX: Use complex decision algorithm to determine near pixels
  //! - CC_CORNER_RULE: Enable corner rule for detecting sharp edges
  //! - CC_ADD_THICK_PIXELS: Add pixel neighbors for "thick" lines (may increase precision but also false splits)
  Value valueFlags(const Value& f = Value::NAV()) {
    if (f.type()) flags(f.getInt());
    return flags_;
  }

  //! @brief Get the detection flags controlling algorithm behavior.
  //! @return The current flags value. See valueFlags() documentation for flag meanings.
  int flags() const { return flags_; }

  //! @brief Set the detection flags controlling algorithm behavior.
  //! @param f The new flags value. See valueFlags() documentation for flag meanings.
  void flags(int f) { flags_ = f; }

  //! @brief Access the gradient object for reading or modification.
  //! @return Reference to the gradient object used internally for edge detection.
  GRAD& grad() { return grad_; }

  //! @brief Access the gradient object for reading (const version).
  //! @return Constant reference to the gradient object used internally for edge detection.
  const GRAD& grad() const { return grad_; }

  //! @brief Detect connected component line segments in the input image.
  //! Processes the image through connected components analysis, splitting and merging segments,
  //! then converts results to line data. Internally calls preprocess(), computeSeg(), splitSeg(),
  //! and computeLines() in sequence.
  //! @param image Input image for line detection (single-channel grayscale or color).
  virtual void detect(const cv::Mat& image) final {
    img_ = image;
    CV_Assert(!img_.empty());

    // init vars
    rows_ = img_.rows;
    cols_ = img_.cols;
    size_ = cols_ * rows_;

    // clear data
    clearData();

    // call initial methods
    this->preprocess();
    // call segmentation methods
    computeSeg();
    splitSeg();
    // create lines
    computeLines();
  }

  //! @brief Get the line data segments detected in the image.
  //! @return Constant reference to vector of LineData structures for detected line segments.
  const LineDataVector& lineDataSegments() const { return segments_; }

  //! @brief Get edge segments that support each detected line segment.
  //! @return Vector of EdgeSegment structures representing the supporting edge segments for line data.
  EdgeSegmentVector lineSupportSegments() const {
    EdgeSegmentVector ret;
    ret.resize(segments_.size());
    for (size_t i = 0; i != segments_.size(); ++i)
      ret[i] = EdgeSegment(segments_[i].begpos(), segments_[i].endpos(), segments_[i].reverse ? ES_REVERSE : ES_NONE,
                           segments_[i].id);
    return ret;
  }

  //! @brief Get edge segments for all detected line data.
  //! @return Vector of EdgeSegment structures representing all line data as edge segments.
  EdgeSegmentVector segments() const {
    EdgeSegmentVector ret;
    ret.resize(lineData_.size());
    for (size_t i = 0; i != lineData_.size(); ++i)
      ret[i] = EdgeSegment(lineData_[i].begpos(), lineData_[i].endpos(), lineData_[i].reverse ? ES_REVERSE : ES_NONE);
    return ret;
  }

 private:
  LineDataVector lineData_{};  ///< Raw connected component segments
  LineDataVector segments_{};  ///< Segments after splitting

  /// @brief Detect connected edge segments from the NMS edge map.
  void computeSeg() {
    lsmap_.create(rows_, cols_, CV_32SC1);
    lsmap_.setTo(0);
    lsmap_.row(0).setTo(-1);
    lsmap_.col(0).setTo(-1);
    lsmap_.row(rows_ - 1).setTo(-1);
    lsmap_.col(cols_ - 1).setTo(-1);

    size_t size = static_cast<size_t>(static_cast<FT>(seeds_.size()) * th_high_ / th_low_);
    points_.clear();
    points_.reserve(size);
    segments_.clear();
    segments_.reserve(static_cast<size_t>(size / static_cast<size_t>(min_pix_ * min_pix_) + 100));

    short dmapStore[28][4] = {{-1, -1, 0, 0},
                              {static_cast<short>(-1 - cols_), -1, -1, 1},
                              {static_cast<short>(-cols_), 0, -1, 2},
                              {static_cast<short>(1 - cols_), 1, -1, 3},
                              {1, 1, 0, 4},
                              {static_cast<short>(1 + cols_), 1, 1, 5},
                              {static_cast<short>(cols_), 0, 1, 6},
                              {static_cast<short>(-1 + cols_), -1, 1, 7},
                              {-1, -1, 0, 0},
                              {static_cast<short>(-1 - cols_), -1, -1, 1},
                              {static_cast<short>(-cols_), 0, -1, 2},
                              {static_cast<short>(1 - cols_), 1, -1, 3},
                              {1, 1, 0, 4},
                              {static_cast<short>(1 + cols_), 1, 1, 5},
                              {static_cast<short>(cols_), 0, 1, 6},
                              {static_cast<short>(-1 + cols_), -1, 1, 7},
                              {-1, -1, 0, 0},
                              {static_cast<short>(-1 - cols_), -1, -1, 1},
                              {static_cast<short>(-cols_), 0, -1, 2},
                              {static_cast<short>(1 - cols_), 1, -1, 3},
                              {1, 1, 0, 4},
                              {static_cast<short>(1 + cols_), 1, 1, 5},
                              {static_cast<short>(cols_), 0, 1, 6},
                              {static_cast<short>(-1 + cols_), -1, 1, 7},
                              {-1, -1, 0, 0},
                              {static_cast<short>(-1 - cols_), -1, -1, 1},
                              {static_cast<short>(-cols_), 0, -1, 2},
                              {static_cast<short>(1 - cols_), 1, -1, 3}};

    char diffmapStore[] = {1, 2, 3, -4, -3, -2, -1, 0, 1, 2, 3, 4, -3, -2, -1};
    char abs_diffmapStore[] = {1, 2, 3, 4, 3, 2, 1, 0, 1, 2, 3, 4, 3, 2, 1};

    char* pemap = emap_.template ptr<char>();
    int* plsmap = lsmap_.template ptr<int>();
    const mag_type* pmag = grad_.magnitude().template ptr<mag_type>();

    const short (*dmap)[4] = &dmapStore[8];
    const short (*pdmap)[4] = dmap;
    const char* diffmap = &diffmapStore[7];
    const char* abs_diffmap = &abs_diffmapStore[7];

    LineData seg(1, 0, 0, false, &this->points_);

    // simple internal structure
    struct State {
      State(int i = 0, int xp = 0, int yp = 0, char d = 0) : idx(i), x(xp), y(yp), dir(d) {}

      int idx{}, x{}, y{};
      char dir{};
    };

    State s{};

    // find next pixel by given direction
    auto find_pixel = [&](State& fs, char edir, char ndir) {
      const int dirIndex = static_cast<int>(ndir);
      int idx2 = fs.idx + pdmap[dirIndex][0];
      char edir2 = pemap[idx2];
      // pixel is already used
      if (edir2 < 0 || plsmap[idx2] || abs_diffmap[static_cast<int>(edir - edir2)] > 1) return false;
      fs.idx = idx2;
      fs.x += pdmap[dirIndex][1];
      fs.y += pdmap[dirIndex][2];
      fs.dir = static_cast<char>(dmap[dirIndex][3]);
      return true;
    };

    // check for thick lines and add pixels
    auto check_dir_add = [&](const State& ls, char ndir) -> void {
      const int dirIndex = static_cast<int>(ndir);
      int idx2 = ls.idx + pdmap[dirIndex][0];
      if (pemap[idx2] < 0 || plsmap[idx2]) return;
      plsmap[idx2] = seg.id;
      this->points_.push_back(PT(ls.x + pdmap[dirIndex][1], ls.y + pdmap[dirIndex][2]));
    };

    // check for thick lines and remove pixels
    auto check_dir_remove = [&](const State& ls, char ndir) -> void {
      int idx2 = ls.idx + pdmap[static_cast<int>(ndir)][0];
      if (pemap[idx2] < 0 || plsmap[idx2]) return;
      plsmap[idx2] = -2;
    };

    std::function<void(const State& ls, char ndir)> check_dir = check_dir_remove;
    if (flags_ & CC_ADD_THICK_PIXELS) check_dir = check_dir_add;

    // find pixel near (fw + left, fw + right) current pixel
    auto find_near_simple = [&](State& fs, char edir) {
      if (find_pixel(fs, edir, edir + 1)) return true;
      if (find_pixel(fs, edir, edir - 1)) return true;
      // if still no pixel was found, check if last direction was != edge map dir
      // and search again
      char diff = diffmap[static_cast<int>(fs.dir - edir)];
      if (std::abs(diff) == 1 && find_pixel(fs, edir, static_cast<char>(edir + (2 * diff)))) return true;

      return false;
    };

    // find pixel near (fw + left, fw + right) current pixel with some checking
    // for the better direction if there is a fork
    auto find_near_complex = [&](State& fs, char edir) {
      State tmp1 = fs;
      // also search one direction before
      if (find_pixel(tmp1, edir, edir + 1)) {
        // we also have to test if direction after is valid
        State tmp2 = fs;
        if (find_pixel(tmp2, edir, edir - 1)) {
          // try to decide for one direction
          char edir1 = pemap[tmp1.idx], edir2 = pemap[tmp2.idx];
          // first try to check if one side has a better fit to the previous edir
          if (edir1 != edir2) {
            if (edir1 == edir) {
              fs = tmp1;
              return true;
            }
            if (edir2 == edir) {
              fs = tmp2;
              return true;
            }
          }
          // still no prove, try to get next pixels
          State tmp3 = tmp1;
          // failed to get pixel, use other dir
          if (!find_pixel(tmp3, edir, edir) && !find_pixel(tmp3, edir, edir + 1)) {
            fs = tmp2;
            return true;
          }
          State tmp4 = tmp2;
          if (!find_pixel(tmp4, edir, edir) && !find_pixel(tmp4, edir, edir - 1)) {
            fs = tmp1;
            return true;
          }
          // got pixels on both sides -> try to decide by difference to main dir or greater gradient magnitude
          if (abs_diffmap[static_cast<int>(edir - tmp3.dir)] > abs_diffmap[static_cast<int>(edir - tmp4.dir)] ||
              (abs_diffmap[static_cast<int>(edir - tmp3.dir)] == abs_diffmap[static_cast<int>(edir - tmp4.dir)] &&
               pmag[tmp2.idx] > pmag[tmp1.idx])) {
            fs = tmp2;
            return true;
          }
          // no decision found, or tmp3 has lesser error or tmp1 has greater gradient mag -> use edir + 1 (tmp1)
        }
        fs = tmp1;
        return true;
      }
      // and after
      if (find_pixel(fs, edir, edir - 1)) return true;

      // if still no pixel was found, check if last direction was != edge map dir
      // and search again
      char diff = diffmap[static_cast<int>(fs.dir - edir)];
      if (std::abs(diff) == 1 && find_pixel(fs, edir, static_cast<char>(edir + (2 * diff)))) return true;

      return false;
    };

    std::function<bool(State & fs, char edir)> find_near = find_near_simple;
    if (flags_ & CC_FIND_NEAR_COMPLEX) find_near = find_near_complex;

    // simple algo to jump over small gaps
    // auto find_gap = [&](State &fs, char edir) {
    auto find_gap = [&](State& fs, char edir) -> bool {
      auto add_gap_pixel = [&](char ndir) {
        const int dirIndex = static_cast<int>(ndir);
        int idx2 = fs.idx + pdmap[dirIndex][0];
        char edir2 = pemap[idx2];
        // pixel is already used
        if (edir2 < 0 || plsmap[idx2] || edir != edir2) return false;
        fs.idx = idx2;
        fs.x += pdmap[dirIndex][1];
        fs.y += pdmap[dirIndex][2];
        fs.dir = static_cast<char>(dmap[dirIndex][3]);
        return true;
      };

      for (int i = 0; i != max_gap_; ++i) {
        const int dirIndex = static_cast<int>(edir);
        fs.idx += pdmap[dirIndex][0];
        fs.x += pdmap[dirIndex][1];
        fs.y += pdmap[dirIndex][2];

        if (plsmap[fs.idx]) break;
        if (add_gap_pixel(edir)) return true;
        if (add_gap_pixel(edir + 1)) return true;
        if (add_gap_pixel(edir - 1)) return true;
      }

      return false;
    };

    // find next pixel without gap detection and no thickness check
    auto find_next_no_check = [&](State& fs) -> bool {
      char edir = pemap[fs.idx];

      // try to find next pixel direction of edge map
      if (find_pixel(fs, edir, edir)) return true;
      return find_near(fs, edir);
    };

    // find next pixel without gap detection
    auto find_next_no_gap = [&](State& fs) -> bool {
      char edir = pemap[fs.idx];

      State ls = fs;
      // try to find next pixel direction of edge map
      if (find_pixel(fs, edir, edir)) {
        // check for bad pixels (only on odd dirs - diagonals)
        if (fs.dir % 2) {
          check_dir(ls, fs.dir - 1);
          check_dir(ls, fs.dir + 1);
        }
        return true;
      }

      return find_near(fs, edir);
    };

    // find next pixel with gap detection
    auto find_next_gap = [&](State& fs) -> bool {
      char edir = pemap[fs.idx];

      State ls = fs;
      // try to find next pixel direction of edge map
      if (find_pixel(fs, edir, edir)) {
        // check for bad pixels (only on odd dirs - diagonals)
        if (fs.dir % 2) {
          check_dir(ls, fs.dir - 1);
          check_dir(ls, fs.dir + 1);
        }
        return true;
      }

      if (find_near(fs, edir)) return true;

      return find_gap(fs, edir);
    };

    std::function<bool(State & fs)> find_next = find_next_no_gap;
    if (max_gap_ > 0) find_next = find_next_gap;

    auto search_no_cr = [&](State state, char) {
      // set map
      plsmap[state.idx] = seg.id;
      // update line point list
      this->points_.push_back(PT(state.x, state.y));

      while (find_next(state)) {
        // set map
        plsmap[state.idx] = seg.id;
        this->points_.push_back(PT(state.x, state.y));
      }
    };

    auto search_cr = [&](State search_state, char ls_dir) {
      State fs, fs2;

      // find next pixels
      while (find_next(fs = search_state)) {
        int diff_s = abs_diffmap[static_cast<int>(ls_dir - search_state.dir)];
        int diff_fs = abs_diffmap[static_cast<int>(ls_dir - fs.dir)];
        //                         |
        // check for hard corner  _|
        if (diff_s > 1 && diff_fs > 1) return;

        //                           |        |
        //                           |       /
        // check for hard corners  _/   or _|
        if (find_next(fs2 = fs)) {
          int diff_fs2 = abs_diffmap[static_cast<int>(ls_dir - fs2.dir)];

          if (diff_fs > 1 && diff_fs2 > 1) {
            //      \     _
            //       \     \    __
            // case _/    _/    _/
            if (diff_fs > 2 && diff_fs2 > 2) {
              // add search_state to current pattern
              // set map and add point to list
              plsmap[search_state.idx] = seg.id;
              this->points_.push_back(PT(search_state.x, search_state.y));
            }
            return;
          }
          //                            |
          //                           /
          // check for hard corner   _|
          if (diff_s == 2 && search_state.dir == fs2.dir) return;
        }
        // set map
        plsmap[search_state.idx] = seg.id;
        this->points_.push_back(PT(search_state.x, search_state.y));
        ls_dir = search_state.dir;
        search_state = fs;
      }

      // set map
      plsmap[search_state.idx] = seg.id;
      this->points_.push_back(PT(search_state.x, search_state.y));
    };


    std::function<void(State s, char)> search = search_no_cr;
    if (flags_ & CC_CORNER_RULE) search = search_cr;


    for_each(seeds_.begin(), seeds_.end(), [&](const PT& p) {
      int idx = static_cast<int>(point2Index(PT(getX(p), getY(p)), cols_));
      if (plsmap[idx]) return;

      State initial_state = State(idx, getX(p), getY(p), pemap[idx]);
      State ls = initial_state;
      seg.p_beg = this->points_.size();
      // CV_Assert(initial_state.x != 83 | initial_state.y != 61);

      // rv: <---, fw: --->
      const short (*rvdmap)[4] = dmap + 4;
      const short (*fwdmap)[4] = dmap;

      switch (initial_state.dir) {
        case 0:  // <---x---> : fw: <---, rv: --->
        case 7:
          // just switch fw with rv
          fwdmap = rvdmap;
          rvdmap = dmap;
          [[fallthrough]];
        case 3:  // <---x---> : rv: <---, fw: --->
        case 4: {
          State ps = initial_state;
          pdmap = fwdmap;
          // check for fw points
          if (!find_next_no_check(ps)) {
            // no fw points found, jump to rv search
            goto rv;
          }

          pdmap = rvdmap;
          // check for rv points
          if (!find_next_no_check(ls)) {
            // if no rv points found, jump to normal fw search
            goto fw;
          }

          // check for rv points
          if (!find_next_no_check(ps = ls)) {
            initial_state = ls;
            // if no rv points found, jump to normal fw search
            goto fw;
          }

          // do rv first
          plsmap[ls.idx] = seg.id;
          this->points_.push_back(PT(ls.x, ls.y));
          search(ps, ls.dir);

          // closed check
          if (this->points_.back() == PT(initial_state.x, initial_state.y)) {
            seg.reverse = fwdmap != dmap;
          } else {
            std::reverse(this->points_.begin() + static_cast<std::ptrdiff_t>(seg.p_beg), this->points_.end());

            // do fw
            pdmap = fwdmap;
            initial_state.dir = ls.dir;
            search(initial_state, ps.dir);

            seg.reverse = fwdmap == dmap;
          }
          seg.p_end = this->points_.size();
        } break;
        case 1:
        case 2:  // rv
        rv:
          pdmap = rvdmap;
          plsmap[initial_state.idx] = seg.id;
          this->points_.push_back(PT(initial_state.x, initial_state.y));

          if (find_next_no_check(initial_state)) search(initial_state, ls.dir);

          seg.p_end = this->points_.size();
          seg.reverse = fwdmap != dmap;
          break;
        case 5:
        case 6:  // fw
        fw:
          pdmap = fwdmap;
          plsmap[initial_state.idx] = seg.id;
          this->points_.push_back(PT(initial_state.x, initial_state.y));

          if (find_next_no_check(initial_state)) search(initial_state, ls.dir);

          seg.p_end = this->points_.size();
          seg.reverse = fwdmap == dmap;
          break;
      }

      if (seg.p_end - seg.p_beg >= static_cast<size_t>(min_pix_)) {
        segments_.push_back(seg);
      }
      ++seg.id;
    });
  }

  void splitSeg() {
    typedef typename PointVector::iterator LinePointIter;
    lineData_.clear();
    lineData_.reserve(static_cast<size_t>(segments_.capacity()));
    const LineData* pseg = nullptr;
    LinePointIter lpbeg = points_.begin();

    // recursive solution
    std::function<void(size_t, size_t)> search;
    search = [&](size_t sbeg, size_t send) {
      size_t s = send - sbeg;
      if (s < static_cast<size_t>(min_pix_)) return;

      if (static_cast<FT>(s) < 2 * err_dist_) {
        lineData_.push_back(LineData(pseg->id, sbeg, send, pseg->reverse, &this->points_));
        return;
      }

      LinePointIter beg = lpbeg + static_cast<std::ptrdiff_t>(sbeg),
                    end = lpbeg + static_cast<std::ptrdiff_t>(send) - 1;
      size_t max_point = sbeg;

      const PT& first = *beg;
      bool no_gap = true;
      // get direction of line
      PT n = (*end - first), a;
      // get normal
      int max_h = getX(n), max_count = 0, h;
      getX(n) = -getY(n);
      getY(n) = max_h;
      max_h = 0;
      ++beg;

      for (; beg != end; ++beg) {
        a = *beg - first;
        if ((h = std::abs(getX(n) * getX(a) + getY(n) * getY(a))) > max_h) {
          max_h = h;
          max_point = static_cast<size_t>(beg - lpbeg);
          max_count = 0;
          no_gap = true;
          continue;
        }
        if (h == max_h && no_gap)
          ++max_count;
        else
          no_gap = false;
      }

      if (max_h > err_dist_ * std::sqrt(squaredNorm(n))) {
        size_t max_end = max_point;

        if (max_count != 0) {
          // corner / center check
          max_end += static_cast<size_t>(max_count);
          if (sbeg + 3 > max_point) {
            max_end = max_point;
          } else if (max_end + 4 > send) {
            max_point = max_end;
          } else {
            PT tmp = this->points_[max_end] - this->points_[max_point];
            float mdir = cv::fastAtan2(static_cast<float>(getY(tmp)), static_cast<float>(getX(tmp)));
            tmp = this->points_[max_point - 1] - this->points_[max_point - 3];
            float bdir = cv::fastAtan2(static_cast<float>(getY(tmp)), static_cast<float>(getX(tmp)));
            tmp = this->points_[max_end + 3] - this->points_[max_end + 1];
            float edir = cv::fastAtan2(static_cast<float>(getY(tmp)), static_cast<float>(getX(tmp)));
            int mbdiff = static_cast<int>(mdir - bdir + 360) % 180;
            int mediff = static_cast<int>(mdir - edir + 360) % 180;

            if (mbdiff < 45 && mediff < 45) {
              max_point += static_cast<size_t>(max_count / 2);
              max_end = max_point + static_cast<size_t>(max_count % 2);
            } else if (mbdiff > mediff) {
              max_end = max_point + (max_count == 1 && mediff > 45);
            } else {
              max_point = max_end - (max_count == 1 && mbdiff > 45);
            }
          }
        }

        search(sbeg, max_point + 1);
        search(max_end, send);
      } else
        lineData_.push_back(LineData(pseg->id, sbeg, send, pseg->reverse, &this->points_));
    };

    for_each(segments_.begin(), segments_.end(), [&](const LineData& seg) {
      pseg = &seg;
      search(seg.p_beg, seg.p_end);
    });
  }

  void computeLines() {
    lineSegments_.reserve(static_cast<size_t>(lineData_.size()));
    typedef typename PointVector::const_iterator const_iter;

    for_each(lineData_.begin(), lineData_.end(), [&](LineData& ldata) {
      if (ldata.size() < static_cast<size_t>(min_pix_)) return;

      const_iter beg = ldata.begin(), end = ldata.end();

      const PT& first = ldata.reverse ? *beg : *(end - 1);
      const PT& last = ldata.reverse ? *(end - 1) : *beg;

      Line l;
      fit_.apply(beg, end, l);

      // correct direction of line
      /*int epnx = getY(first) - getY(last);
      int epny = getX(last) - getX(first);
      if (epnx * l.normalX() + epny * l.normalY() < 0)
          l.normalFlip();*/

      lineSegments_.push_back(LineSegment(l, first, last));
    });
  }
};

}  // namespace lsfm
