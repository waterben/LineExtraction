//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file edge_pattern.hpp
/// @brief Pattern-based edge segment detector.
/// Implements edge segment detection using pattern matching and structural analysis
/// to identify connected edge segments with consistent direction.

#pragma once

#include <edge/edge_segment.hpp>
#include <utility/check.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
// #define NO_EDGE_THICK_CHECK
// #define NO_GRADIENT_MAX_CHECK
// #define NO_ADDED_SEEDS

namespace lsfm {

/// @brief Pattern-based edge segment detector with structural matching.
/// Traces edge chains and describes each as a sequence of primitives, runs of pixels that end at a
/// change of direction. Primitives that repeat, within the pattern tolerance, are merged into one
/// pattern.
/// @tparam MT Magnitude data type (typically float or uchar)
/// @tparam NUM_DIR Number of directions to consider (4 or 8)
/// @tparam USE_CORNER_RULE Whether to apply corner detection rule for pattern matching
template <class MT, int NUM_DIR = 8, bool USE_CORNER_RULE = false>
class EsdPattern : public EsdBasePattern<MT, index_type> {
  cv::Mat dir_;          ///< @brief Encoded direction map for each edge pixel
  char* pdir_{nullptr};  ///< @brief Pointer to direction data for faster access

#ifdef DRAW_MODE
  cv::Mat draw;   ///< Debug visualization of pattern matching and linking
  cv::Vec3b col;  ///< Current pattern color for debug visualization
#endif

  int dmapStore_[20];          ///< @brief Direction offset lookup table with wraparound space
  char abs_diffmapStore_[15];  ///< @brief Precomputed absolute difference for direction angles

  const int* dmap{nullptr};    ///< @brief Pointer to direction offset map (centered at index 8)
  const int* pdmap{nullptr};   ///< @brief Current direction map pointer (rvdmap or fwdmap)
  const int* rvdmap{nullptr};  ///< @brief Reverse direction map for backward traversal
  const int* fwdmap{nullptr};  ///< @brief Forward direction map for forward traversal
  const MT* pmag_{nullptr};    ///< @brief Pointer to gradient magnitude data

  int minPixels_,  ///< @brief Minimum segment length filter
      maxGap_,     ///< @brief Maximum allowed gap when linking patterns
      patTol_;     ///< @brief Pattern tolerance for matching primitive sequences
  float magMul_,   ///< @brief Magnitude multiplier for gap penalty calculation
      magTh_;      ///< @brief Magnitude threshold for edge acceptance
#ifndef NO_ADDED_SEEDS
  IndexVector addedSeeds_;  ///< @brief Cache of seed points for deferred processing
#endif

  using EsdBase<MT, index_type>::points_;
  using EsdBase<MT, index_type>::segments_;
  EdgeSegmentVector patterns_;         ///< @brief Extracted primitive patterns from edges
  EdgeSegmentVector patternSegments_;  ///< @brief Segments composed of linked patterns

 public:
  /// @brief Primitive pattern element: a run of pixels along one direction, or the unit a pattern repeats.
  struct Primitive {
    /// @brief Construct a primitive pattern element.
    /// @param s Length of the primitive in pixels
    /// @param d Quantized direction of the primitive, -1 if not set
    /// @param dn Quantized direction that ended the primitive, -1 if not set
    Primitive(unsigned int s = 0, char d = -1, char dn = -1) : size(s), dir(d), dir_next(dn) {}

    /// @brief Length in pixels; for a repeating pattern, the mean length of one repetition
    unsigned int size;

    /// @brief Primary direction of pixels in this primitive
    char dir;

    /// @brief Quantized direction that ended this primitive, -1 if none did
    char dir_next;

    /// @brief Match this primitive against another with tolerance.
    /// Matches if directions are the same and sizes are within tolerance.
    /// @param rhs Right-hand side primitive to compare
    /// @param tol Tolerance for size difference
    /// @return True if primitives match within tolerance
    inline bool match(const Primitive& rhs, int tol) const {
      return dir == rhs.dir &&
             (size == rhs.size || std::abs(static_cast<int>(size) - static_cast<int>(rhs.size)) <= tol);
    }

    /// @brief Check equality of two primitives.
    /// Primitives are equal if size, direction, and direction change are all equal.
    /// @param rhs Right-hand side primitive to compare
    /// @return True if primitives are exactly equal
    inline bool operator==(const Primitive& rhs) const {
      return size == rhs.size && dir == rhs.dir && dir_next == rhs.dir_next;
    }

    /// @brief Check inequality of two primitives.
    /// @param rhs Right-hand side primitive to compare
    /// @return True if primitives are not equal
    inline bool operator!=(const Primitive& rhs) const { return !operator==(rhs); }
  };

 private:
  std::vector<Primitive> primitives_;

 public:
  /// @brief Vector of primitive pattern elements
  typedef std::vector<Primitive> PrimitiveVector;

  /// @brief Construct a pattern-based edge detector.
  /// @param minPix A segment is kept only if it has more than this many pixels (default: 10)
  /// @param maxGap Maximum number of successive pixels without a direction that a trace may cross (default: 3)
  /// @param magMul A pixel followed by magnitude alone may have at most this multiple of the current pixel's
  /// magnitude (default: 3.0)
  /// @param magTh Lowest magnitude of a pixel followed by magnitude alone (default: 5.0)
  /// @param pat_tol Largest length difference in pixels between matching primitives (default: 2)
  /// @throws cv::Exception If maxGap is negative.
  EsdPattern(int minPix = 10, int maxGap = 3, float magMul = 3, float magTh = 5, int pat_tol = 2)
      : EsdBasePattern<MT, index_type>(),
        dir_(),
        pdir_(nullptr),
        minPixels_(minPix),
        maxGap_(checkAtLeast("edge_max_gap", maxGap, 0)),
        patTol_(pat_tol),
        magMul_(magMul),
        magTh_(magTh),
#ifndef NO_ADDED_SEEDS
        addedSeeds_(),
#endif
        patterns_(),
        patternSegments_(),
        primitives_() {
    dmap = &dmapStore_[8];
    rvdmap = dmap - 4;
    fwdmap = dmap;

    this->add("edge_min_pixels",
              std::bind(&EsdPattern<MT, NUM_DIR, USE_CORNER_RULE>::valueMinPixel, this, std::placeholders::_1),
              "Minimal number of support pixels.");
    this->add("edge_max_gap",
              std::bind(&EsdPattern<MT, NUM_DIR, USE_CORNER_RULE>::valueMaxGap, this, std::placeholders::_1),
              "Maximum pixel number of gaps.");
    this->add("edge_mag_mul",
              std::bind(&EsdPattern<MT, NUM_DIR, USE_CORNER_RULE>::valueMagMul, this, std::placeholders::_1),
              "Magnitude multiplicator.");
    this->add("edge_mag_th",
              std::bind(&EsdPattern<MT, NUM_DIR, USE_CORNER_RULE>::valueMagThreshold, this, std::placeholders::_1),
              "Magnitude threshold.");
    this->add("edge_pat_tol",
              std::bind(&EsdPattern<MT, NUM_DIR, USE_CORNER_RULE>::valuePatThreshold, this, std::placeholders::_1),
              "Pattern tolerance.");
  }

  EsdPattern(const EsdPattern&) = delete;
  EsdPattern& operator=(const EsdPattern&) = delete;

  /// @brief Get or set the minimum segment length via value interface.
  ///
  /// @param mp Value object with the new minimum; Value::NAV() only reads
  /// @return Minimum segment length, after the change if one was made
  Value valueMinPixel(const Value& mp = Value::NAV()) {
    if (mp.type()) minPixels(mp.getInt());
    return minPixels_;
  }

  /// @brief Get the minimum segment length.
  ///
  /// @return A segment is kept only if it has more than this many pixels
  int minPixels() const { return minPixels_; }

  /// @brief Set the minimum segment length.
  ///
  /// @param mp A segment is kept only if it has more than this many pixels; a negative value acts as 0
  void minPixels(int mp) { minPixels_ = mp; }

  /// @brief Get or set the maximum gap via value interface.
  ///
  /// @param mg Value object with the new maximum gap; Value::NAV() only reads
  /// @return Maximum gap, after the change if one was made
  /// @throws cv::Exception If the new value is negative.
  Value valueMaxGap(const Value& mg = Value::NAV()) {
    if (mg.type()) maxGap(mg.getInt());
    return maxGap_;
  }

  /// @brief Get maximum allowed gap in pixels.
  /// @return Current maximum gap setting
  int maxGap() const { return maxGap_; }

  /// @brief Set maximum allowed gap in pixels.
  /// @param mg New maximum gap value, 0 or more
  /// @throws cv::Exception If the value is negative.
  void maxGap(int mg) { maxGap_ = checkAtLeast("edge_max_gap", mg, 0); }

  /// @brief Get or set the limit of the magnitude increase via value interface.
  ///
  /// @param mm Value object with the new factor; Value::NAV() only reads
  /// @return Factor on the magnitude of the current pixel, after the change if one was made
  Value valueMagMul(const Value& mm = Value::NAV()) {
    if (mm.type()) magMul(mm.getFloat());
    return magMul_;
  }

  /// @brief Get the limit of the magnitude increase for pixels followed by magnitude.
  ///
  /// @return Factor on the magnitude of the current pixel
  float magMul() const { return magMul_; }

  /// @brief Set the limit of the magnitude increase for pixels followed by magnitude.
  ///
  /// @param mm Factor on the magnitude of the current pixel; a candidate with a larger magnitude is not followed
  void magMul(float mm) { magMul_ = mm; }

  /// @brief Get or set the magnitude threshold via value interface.
  ///
  /// @param mt Value object with the new threshold; Value::NAV() only reads
  /// @return Magnitude threshold, after the change if one was made
  Value valueMagThreshold(const Value& mt = Value::NAV()) {
    if (mt.type()) magThresold(mt.getFloat());
    return magTh_;
  }

  /// @brief Get the magnitude threshold.
  ///
  /// @return Lowest magnitude a pixel followed by magnitude alone may have
  float magThresold() const { return magTh_; }

  /// @brief Set the magnitude threshold.
  ///
  /// @param mt Lowest magnitude a pixel followed by magnitude alone may have
  void magThresold(float mt) { magTh_ = mt; }

  /// @brief Get or set the pattern tolerance via value interface.
  ///
  /// @param pl Value object with the new tolerance; Value::NAV() only reads
  /// @return Pattern tolerance, after the change if one was made
  Value valuePatThreshold(const Value& pl = Value::NAV()) {
    if (pl.type()) patternThreshold(pl.getInt());
    return patTol_;
  }

  /// @brief Get the pattern tolerance.
  ///
  /// @return Largest difference in pixels between the lengths of two primitives that still match
  int patternThreshold() const { return patTol_; }

  /// @brief Set the pattern tolerance.
  ///
  /// @param pl Largest difference in pixels between the lengths of two primitives that still match; the value is
  /// not checked
  void patternThreshold(int pl) { patTol_ = pl; }

  using EsdBasePattern<MT, index_type>::detect;

  /// @brief Trace the edge pixels of a direction map and split them into primitives and patterns.
  ///
  /// The seeds are processed in order, each traced in both directions; a seed already taken by an earlier chain is
  /// skipped. Pixels found beside a chain may be queued as further seeds. The results of an earlier call are
  /// replaced. The border pixels are never used; the direction map is copied, so the input is not modified.
  ///
  /// @param dir Direction map (CV_8S, continuous), negative where there is no edge pixel
  /// @param mag Magnitude map (continuous) with elements of type MT, same size as dir
  /// @param seeds Linear indices of the pixels to start tracing at
  void detect(const cv::Mat& dir, const cv::Mat& mag, const IndexVector& seeds) {
    pmag_ = mag.ptr<MT>();
    points_.clear();
    points_.reserve(seeds.size() * 3);
    segments_.clear();
    primitives_.clear();
    primitives_.reserve(seeds.size() / 2);
    patterns_.clear();
    patterns_.reserve(seeds.size() / 2);
    patternSegments_.clear();
    patternSegments_.reserve(seeds.size() / 3);
    dir_ = dir.clone();
    dir_.row(0).setTo(-2);
    dir_.row(dir.rows - 1).setTo(-2);
    dir_.col(0).setTo(-2);
    dir_.col(dir.cols - 1).setTo(-2);
    pdir_ = dir_.ptr<char>();
#ifndef NO_ADDED_SEEDS
    addedSeeds_.clear();
#endif

#ifdef DRAW_MODE
    draw.create(dir_.size(), CV_8UC3);
    draw.setTo(0);
#endif

    dmapStore_[0] = dmapStore_[8] = dmapStore_[16] = 1;
    dmapStore_[1] = dmapStore_[9] = dmapStore_[17] = dir.cols + 1;
    dmapStore_[2] = dmapStore_[10] = dmapStore_[18] = dir.cols;
    dmapStore_[3] = dmapStore_[11] = dmapStore_[19] = dir.cols - 1;
    dmapStore_[4] = dmapStore_[12] = -1;
    dmapStore_[5] = dmapStore_[13] = -1 - dir.cols;
    dmapStore_[6] = dmapStore_[14] = -dir.cols;
    dmapStore_[7] = dmapStore_[15] = 1 - dir.cols;


    if (USE_CORNER_RULE) {
      for_each(seeds.begin(), seeds.end(), [&](index_type idx) { searchC(idx); });

      size_t c = 0;
      while (c != addedSeeds_.size()) searchC(addedSeeds_[c++]);
    } else {
      for_each(seeds.begin(), seeds.end(), [&](index_type idx) { search(idx); });

#ifndef NO_ADDED_SEEDS
      size_t c = 0;
      while (c != addedSeeds_.size()) search(addedSeeds_[c++]);
#endif
    }

    // std::cout << "link - added seeds: " << addedSeeds_.size() << std::endl;
  }

  /// @brief Get the name of this detector.
  ///
  /// @return "pattern"
  std::string name() const { return "pattern"; }

  /// @brief Get the edge segments as ranges of points().
  ///
  /// The segments are built from patternSegments() on the first call after detect(), which makes that first call
  /// unsafe to run from several threads at once.
  ///
  /// @return One segment per pattern segment, with the same flags
  const EdgeSegmentVector& segments() const {
    // convert pattern segments to point segments
    if (segments_.empty()) {
      segments_.reserve(patternSegments_.size());
      for_each(patternSegments_.begin(), patternSegments_.end(), [this](const EdgeSegment& e) {
        segments_.push_back(
            EdgeSegment(this->patterns_[e.begin()].begin(), this->patterns_[e.end() - 1].end(), e.flags()));
      });
    }
    return segments_;
  }
  /// @brief Get the primitives of the extracted patterns.
  ///
  /// @return One primitive for each entry of patterns(), in the same order
  const PrimitiveVector& primitives() const { return primitives_; }


  /// @brief Get the patterns, each a run of pixels described by one primitive.
  ///
  /// @return Ranges of indices into points()
  const EdgeSegmentVector& patterns() const { return patterns_; }

  /// @brief Get the pattern segments, each a chain of successive patterns.
  ///
  /// @return Ranges of indices into patterns(), not into points()
  const EdgeSegmentVector& patternSegments() const { return patternSegments_; }

 private:
  /// @brief Internal pattern container linking a primitive with its segment range.
  /// Used internally to track extracted primitives and their pixel indices during processing.
  struct Pattern {
    /// @brief Construct a pattern container.
    /// @param b Beginning index in patterns_ vector
    /// @param e Ending index in patterns_ vector
    Pattern(size_t b = 0, size_t e = 0) : prim(), seg(b, e) {}

    Primitive prim;   ///< @brief Primitive pattern descriptor
    EdgeSegment seg;  ///< @brief Segment range referencing pixels in this pattern
  };

  /// @brief Check if an adjacent pixel is valid and unvisited in specified direction.
  /// Validates neighbor availability and direction compatibility. May enqueue new seed
  /// if direction mismatch detected.
  /// @param idx Current pixel index
  /// @param dir Desired movement direction
  /// @return Adjacent pixel index if valid, 0 otherwise
  inline index_type checkAdjacent(index_type idx, char dir) {
    const int dirIndex = directionIndex(dir);
    const ptrdiff_t offset = pdmap[dirIndex];
    index_type nidx = static_cast<index_type>(static_cast<ptrdiff_t>(idx) + offset);
    char ndir = pdir_[nidx];
    // is pixel already used / not set and direction is -+1
    // if (ndir < 0 || absDiff<NUM_DIR>(dir-ndir) > 1)
    //    return 0;
    if (ndir < 0) return 0;
    if (absDiff<NUM_DIR>(dir - ndir) > 1) {
#ifndef NO_ADDED_SEEDS
      addedSeeds_.push_back(idx);
#endif
      return 0;
    }
    return nidx;
  }

  // check for valid adjacent pixel by magnitude and given direction and return new index
  inline index_type checkAdjacentMag(index_type idx, char& dir) {
    char dirn = static_cast<char>(dir - 1);
    char dirp = static_cast<char>(dir + 1);

    const int dirIndex = directionIndex(dir);
    const int dirnIndex = directionIndex(dirn);
    const int dirpIndex = directionIndex(dirp);
    const ptrdiff_t offset = pdmap[dirIndex];
    const ptrdiff_t offsetN = pdmap[dirnIndex];
    const ptrdiff_t offsetP = pdmap[dirpIndex];
    index_type nidx = static_cast<index_type>(static_cast<ptrdiff_t>(idx) + offset);
    index_type nidxn = static_cast<index_type>(static_cast<ptrdiff_t>(idx) + offsetN);
    index_type nidxp = static_cast<index_type>(static_cast<ptrdiff_t>(idx) + offsetP);

    MT v = pmag_[nidx];
    MT vn = pmag_[nidxn];
    MT vp = pmag_[nidxp];

    if (vn > v) {
      if (vp > vn) {
        v = vp;
        nidx = nidxp;
        dirn = dirp;
#ifndef NO_ADDED_SEEDS
        addedSeeds_.push_back(nidxn);
#endif
      } else {
#ifndef NO_ADDED_SEEDS
        // before v takes the value of the chosen side: the other side is kept if it beats the pixel straight ahead
        if (vp > v) addedSeeds_.push_back(nidxp);
#endif
        v = vn;
        nidx = nidxn;
      }
    } else if (vp > v) {
      v = vp;
      nidx = nidxp;
      dirn = dirp;
    } else {
      // The pixel straight ahead is kept, and with it the direction. Turning here would turn once more at every
      // pixel of a gap, away from the edge.
      dirn = dir;
    }

    // is pixel already used or border or no magnitude
    const float vf = static_cast<float>(v);
    const float vmag = static_cast<float>(pmag_[idx]);
    if (vf < magTh_ || pdir_[nidx] < -1 || vf > magMul_ * vmag) return 0;
    dir = dirn;
    return nidx;
  }

#ifndef NO_EDGE_THICK_CHECK

  // check for thick lines and remove pixels
  inline void checkThick(index_type idx, char dir) {
    const ptrdiff_t offset = pdmap[directionIndex(dir)];
    index_type nidx = static_cast<index_type>(static_cast<ptrdiff_t>(idx) + offset);
    if (pdir_[nidx] < 0) return;
    pdir_[nidx] = -4;
  }

  // check for thick lines and remove pixels
  inline void checkThickMag(index_type idx, char dir) {
    const ptrdiff_t offset = pdmap[directionIndex(dir)];
    index_type nidx = static_cast<index_type>(static_cast<ptrdiff_t>(idx) + offset);
    if (pdir_[nidx] < -1) return;
    pdir_[nidx] = -4;
  }

#  ifndef NO_GRADIENT_MAX_CHECK
  // find pixel near (fw + left, fw + right) current pixel
  inline index_type findNear(index_type idx, char& dir) {
    index_type nidxp = checkAdjacent(idx, dir + 1);
    index_type nidxn = checkAdjacent(idx, dir - 1);
    if (nidxn == 0 && nidxp == 0) {
      nidxp = checkAdjacentMag(idx, dir);
      if (nidxp) {
        // check for bad pixels (only on odd dirs - diagonals)
        if (dir % 2) {
          checkThickMag(idx, dir - 1);
          checkThickMag(idx, dir + 1);
        }
      }
    } else if (nidxp == 0) {
      checkThick(idx, dir - 2);
      nidxp = nidxn;
      --dir;
    } else if (nidxn == 0) {
      checkThick(idx, dir + 2);
      ++dir;
    } else {
      if (pmag_[nidxn] > pmag_[nidxp]) {
#    ifndef NO_ADDED_SEEDS
        addedSeeds_.push_back(nidxp);
#    endif
        nidxp = nidxn;
        checkThick(idx, dir - 2);
        --dir;
      } else {
#    ifndef NO_ADDED_SEEDS
        addedSeeds_.push_back(nidxn);
#    endif
        checkThick(idx, dir + 2);
        ++dir;
      }
    }

    return nidxp;
  }
#  else
  // find pixel near (fw + left, fw + right) current pixel
  inline index_type findNear(index_type idx, char& dir) {
    ++dir;
    index_type nidx = checkAdjacent(idx, dir);
    if (nidx) {
      checkThick(idx, dir + 1);
      return nidx;
    }
    dir -= 2;
    nidx = checkAdjacent(idx, dir);
    if (nidx) {
      checkThick(idx, dir - 1);
      return nidx;
    }
    ++dir;
    nidx = checkAdjacentMag(idx, dir);
    if (nidx) {
      // check for bad pixels (only on odd dirs - diagonals)
      if (dir % 2) {
        checkThickMag(idx, dir - 1);
        checkThickMag(idx, dir + 1);
      }
    }
    return nidx;
  }
#  endif

  // find adjacent pixel
  inline index_type findAdjacent(index_type idx, char& dir) {
    index_type nidx = checkAdjacent(idx, dir);
    // try to find next pixel direction of edge map
    if (nidx) {
      // check for bad pixels (only on odd dirs - diagonals)
      if (dir % 2) {
        checkThick(idx, dir - 1);
        checkThick(idx, dir + 1);
      }
      return nidx;
    }
    return findNear(idx, dir);
  }

#else

#  ifndef NO_GRADIENT_MAX_CHECK
  inline index_type findNear(index_type idx, char& dir) {
    char dirp = static_cast<char>(dir + 1);
    char dirn = static_cast<char>(dir - 1);
    index_type nidxp = checkAdjacent(idx, dirp);
    index_type nidxn = checkAdjacent(idx, dirn);
    if (nidxp == 0 && nidxn == 0) {
      nidxp = checkAdjacentMag(idx, dir);
    } else if (pmag_[nidxn] > pmag_[nidxp]) {
      nidxp = nidxn;
      dir = dirn;
    } else {
      dir = dirp;
    }
    return nidxp;
  };
#  else
  inline index_type findNear(index_type idx, char& dir) {
    ++dir;
    index_type nidx = checkAdjacent(idx, dir);
    if (nidx == 0) {
      dir -= 2;
      nidx = checkAdjacent(idx, dir);
    }
    if (nidx == 0) {
      ++dir;
      nidx = checkAdjacentMag(idx, dir);
    }
    return nidx;
  };
#  endif

  // find next pixel without thickness check
  inline index_type findAdjacent(index_type idx, char& dir) {
    index_type nidx = checkAdjacent(idx, dir);
    return nidx ? nidx : findNear(idx, dir);
  }
#endif

  // find next pixel (simple, for direct call)
  inline index_type findAdjacent(index_type idx) {
    char dir = pdir_[idx];
    if (dir < 0) return 0;
    index_type nidx = checkAdjacent(idx, dir);
    if (nidx == 0) {
      nidx = checkAdjacent(idx, dir - 1);
    }
    if (nidx == 0) {
      nidx = checkAdjacent(idx, dir + 1);
    }
    return nidx;
  }

  void extractSegment(index_type idx, Pattern lp, Pattern p, char& ls_dir) {
    char tdir, dir = pdir_[idx];
    // can happen e.g. by thick check, that is removing a found pixel for fw/rv search -> double check
    if (dir < 0) return;
    int gap = 0;
    size_t nidx;

    auto checkEnd = [&]() {
      // only need to add current pattern with termination flag
      if (lp.prim.size == 0) {
        if (p.prim.size) {
          p.seg.end(points_.size());
          patterns_.push_back(p.seg);
          primitives_.push_back(p.prim);
        }
      }
      // current pattern fits to last, merge and reset
      else if (lp.prim.match(p.prim, patTol_)) {
        lp.seg.end(points_.size());
        patterns_.push_back(lp.seg);
        primitives_.push_back(lp.prim);
        lp = Pattern();
      }
      // add last and current pattern and reset
      else {
        patterns_.push_back(lp.seg);
        primitives_.push_back(lp.prim);
        ;
        lp = Pattern();
        if (p.prim.size) {
          p.seg.end(points_.size());
          patterns_.push_back(p.seg);
          primitives_.push_back(p.prim);
        }
      }
    };

    while (idx && gap <= maxGap_) {
      nidx = findAdjacent(idx, dir);
#ifdef DRAW_MODE
      draw.ptr<cv::Vec3b>()[idx] = col;
      if (nidx) draw.ptr<cv::Vec3b>()[nidx] = cv::Vec3b(255, 255, 255);
      cv::imshow("draw", draw);
      cv::waitKey(1);
#endif
      points_.push_back(idx);
      pdir_[idx] = -3;
      dir = fixDir8(dir);
      // update pattern pixel count and segments states
      ++p.prim.size;

      // if we have more than two pixels and a direction change, check pattern
      if (p.prim.size > 1 && ls_dir != dir) {
        // get new direction
        p.prim.dir_next = dir;

        // if direction change is to big, stop pattern
        if (absDiff<NUM_DIR>(ls_dir - dir) > 1) {
          checkEnd();
        }
        // if no last pattern exist, just store current pattern as last and continue
        else if (lp.prim.size == 0) {
          lp = p;
          lp.seg.end(points_.size());
        } else if (lp.prim.match(p.prim, patTol_)) {
          // current pattern equals last pattern, update lp size and prim size
          if (lp.prim.dir_next == p.prim.dir_next) {
            const double repeat = static_cast<double>(lp.seg.size()) / lp.prim.size + 1.0;
            lp.seg.end(points_.size());
            const double newSize = static_cast<double>(lp.seg.size()) / repeat;
            lp.prim.size = static_cast<unsigned int>(std::lround(newSize));
          }
          // no more repeat, but current element fits to last, add last pattern and reset to no last pattern
          else {
            lp.seg.end(points_.size());
            patterns_.push_back(lp.seg);
            primitives_.push_back(lp.prim);
            lp = Pattern();
          }
        }
        // no repeat, no fit -> store last pattern to list and replace with current pattern
        else {
          //  check if last pattern fits to current and previous  -> split
          size_t lp_size = lp.seg.size();
          if (lp.prim.size == lp_size && lp_size > 1 && patterns_.size() && lp.prim.dir == p.prim.dir &&
              lp.prim.dir_next == p.prim.dir_next) {
            EdgeSegment& blps = patterns_.back();
            Primitive& blpp = primitives_.back();
            if (lp.prim.dir == blpp.dir) {
              const unsigned int s = blpp.size + p.prim.size;
              // 64 bit: twice the tolerance of any accepted value
              const std::int64_t tolerance = std::int64_t{2} * patTol_;
              const std::int64_t difference = static_cast<std::int64_t>(lp_size) - static_cast<std::int64_t>(s);
              if (std::abs(difference) <= tolerance) {
                const double numerator = static_cast<double>(lp.seg.size()) * static_cast<double>(blpp.size);
                const unsigned int blpadd = static_cast<unsigned int>(std::lround(numerator / static_cast<double>(s)));
                blps.end(blps.end() + blpadd);
                p.seg.begin(blps.end());
                goto update_lp;
              }
            }
          }

          patterns_.push_back(lp.seg);
          primitives_.push_back(lp.prim);
        update_lp:
          lp = p;
          lp.seg.end(points_.size());
        }
        // reset current pattern
        p = Pattern(points_.size());
      }
      // update main direction of pattern
      else {
        p.prim.dir = dir;
      }

      ls_dir = dir;
      tdir = pdir_[nidx];
      if (tdir > -1) {
        dir = tdir;
        gap = 0;
      } else
        ++gap;

      idx = nidx;
    }
    checkEnd();
  }

  void pattern_reverse(EdgeSegmentVector::iterator beg, EdgeSegmentVector::iterator end) {
    size_t po_beg = beg->begin();
    size_t po_end = (end - 1)->end();
    auto first = points_.begin() + static_cast<std::ptrdiff_t>(po_beg);
    auto last = points_.begin() + static_cast<std::ptrdiff_t>(po_end);
    std::reverse(first, last);
    while (beg < end) {
      --end;
      EdgeSegment tmp = *beg;
      end->moveTo(po_beg);
      po_beg += end->size();
      *beg = *end;
      po_end -= tmp.size();
      tmp.moveTo(po_end);
      *end = tmp;
      ++beg;
    }
  };

  void search(index_type idx) {
    char dir = pdir_[idx];
    if (dir < 0) return;
    char ls_dir = -1;
    size_t pat_seg_beg = patterns_.size(), point_seg_beg = points_.size();
    Pattern lp, p(point_seg_beg);
#ifdef DRAW_MODE
    cv::RNG& rng = cv::theRNG();
    col = cv::Vec3b(20 + rng.uniform(0, 225), 20 + rng.uniform(0, 225), 20 + rng.uniform(0, 225));
#endif

    // check for fw points
    pdmap = fwdmap;
    if (!findAdjacent(idx)) {
      // no fw points found, do rv search
      pdmap = rvdmap;
      extractSegment(idx, lp, p, ls_dir);
      if (patterns_.size() > pat_seg_beg &&
          points_.size() - point_seg_beg > static_cast<size_t>(std::max(minPixels_, 0)))
        patternSegments_.push_back(EdgeSegment(pat_seg_beg, patterns_.size(), ES_REVERSE));
      return;
    }

    // check for rv points
    pdmap = rvdmap;
    index_type ridx = findAdjacent(idx);
    if (!ridx) {
      // if no rv points found, do fw search
      pdmap = fwdmap;
      extractSegment(idx, lp, p, ls_dir);
      if (patterns_.size() > pat_seg_beg &&
          points_.size() - point_seg_beg > static_cast<size_t>(std::max(minPixels_, 0)))
        patternSegments_.push_back(EdgeSegment(pat_seg_beg, patterns_.size()));
      return;
    }

    // do rv first
    extractSegment(ridx, lp, p, ls_dir);

    // closed check
    if (points_.back() == idx) {
      if (patterns_.size() > pat_seg_beg &&
          points_.size() - point_seg_beg > static_cast<size_t>(std::max(minPixels_, 0)))
        patternSegments_.push_back(EdgeSegment(pat_seg_beg, patterns_.size(), ES_REVERSE | ES_CLOSED));
      return;
    }

    pattern_reverse(patterns_.begin() + static_cast<typename std::vector<EdgeSegment>::difference_type>(pat_seg_beg),
                    patterns_.end());
    std::reverse(primitives_.begin() + static_cast<typename std::vector<Primitive>::difference_type>(pat_seg_beg),
                 primitives_.end());

    // get current pattern
    p.seg = patterns_.back();
    p.prim = primitives_.back();
    ls_dir = p.prim.dir;

    patterns_.pop_back();
    primitives_.pop_back();

    // do fw
    pdmap = fwdmap;
    extractSegment(idx, lp, p, ls_dir);
    if (patterns_.size() > pat_seg_beg && points_.size() - point_seg_beg > static_cast<size_t>(std::max(minPixels_, 0)))
      patternSegments_.push_back(EdgeSegment(pat_seg_beg, patterns_.size()));
  }

  /// @brief Adds the patterns of an edge as one segment, or as several where its direction turns by more than a step.
  /// @param pat_seg_beg First pattern of the edge.
  /// @param point_seg_beg First point of the edge.
  /// @param flags Flags of the whole edge. A part keeps the order of its points, but is not closed.
  inline void addPatternSegments(size_t pat_seg_beg, size_t point_seg_beg, int flags = 0) {
    const int part_flags = flags & ES_REVERSE;
    if (patterns_.size() > pat_seg_beg &&
        points_.size() - point_seg_beg > static_cast<size_t>(std::max(minPixels_, 0))) {
      if (patterns_.size() - pat_seg_beg == 1)
        patternSegments_.push_back(EdgeSegment(pat_seg_beg, patterns_.size(), flags));
      else if (patterns_.size() - pat_seg_beg == 2) {
        if (absDiff<NUM_DIR>(primitives_[pat_seg_beg].dir - primitives_[pat_seg_beg + 1].dir) > 1 &&
            patterns_[pat_seg_beg].size() > 3 && patterns_[pat_seg_beg + 1].size() > 3) {
          patternSegments_.push_back(EdgeSegment(pat_seg_beg, pat_seg_beg + 1, part_flags));
          patternSegments_.push_back(EdgeSegment(pat_seg_beg + 1, pat_seg_beg + 2, part_flags));
        } else
          patternSegments_.push_back(EdgeSegment(pat_seg_beg, patterns_.size(), flags));
      } else {
        size_t tmp = pat_seg_beg;
        for (size_t i = pat_seg_beg + 1; i < patterns_.size() - 1; ++i) {
          if (absDiff<NUM_DIR>(primitives_[i - 1].dir - primitives_[i].dir) > 1 && patterns_[i - 1].size() > 3 &&
              patterns_[i].size() > 3) {
            patternSegments_.push_back(EdgeSegment(pat_seg_beg, i, part_flags));
            pat_seg_beg = i;
            continue;
          }
          if (patterns_[i].size() < 3 && absDiff<NUM_DIR>(primitives_[i - 1].dir - primitives_[i + 1].dir) > 1 &&
              patterns_[i - 1].size() > 3 && patterns_[i + 1].size() > 3) {
            patternSegments_.push_back(EdgeSegment(pat_seg_beg, i, part_flags));
            pat_seg_beg = i + 1;
          }
        }
        if (pat_seg_beg < patterns_.size())
          patternSegments_.push_back(
              EdgeSegment(pat_seg_beg, patterns_.size(), pat_seg_beg == tmp ? flags : part_flags));
      }
    }
  }

  void searchC(index_type idx) {
    char dir = pdir_[idx];
    if (dir < 0) return;
    char ls_dir = -1;
    size_t pat_seg_beg = patterns_.size(), point_seg_beg = points_.size();
    Pattern lp, p(point_seg_beg);
#ifdef DRAW_MODE
    cv::RNG& rng = cv::theRNG();
    col = cv::Vec3b(20 + rng.uniform(0, 225), 20 + rng.uniform(0, 225), 20 + rng.uniform(0, 225));
#endif

    // check for fw points
    pdmap = fwdmap;
    if (!findAdjacent(idx)) {
      // no fw points found, do rv search
      pdmap = rvdmap;
      extractSegment(idx, lp, p, ls_dir);
      addPatternSegments(pat_seg_beg, point_seg_beg, ES_REVERSE);
      return;
    }

    // check for rv points
    pdmap = rvdmap;
    index_type ridx = findAdjacent(idx);
    if (!ridx) {
      // if no rv points found, do fw search
      pdmap = fwdmap;
      extractSegment(idx, lp, p, ls_dir);
      addPatternSegments(pat_seg_beg, point_seg_beg);
      return;
    }

    // do rv first
    extractSegment(ridx, lp, p, ls_dir);

    // closed check
    if (points_.back() == idx) {
      addPatternSegments(pat_seg_beg, point_seg_beg, ES_REVERSE | ES_CLOSED);
      return;
    }

    pattern_reverse(patterns_.begin() + static_cast<typename std::vector<EdgeSegment>::difference_type>(pat_seg_beg),
                    patterns_.end());
    std::reverse(primitives_.begin() + static_cast<typename std::vector<Primitive>::difference_type>(pat_seg_beg),
                 primitives_.end());

    // get current pattern
    p.seg = patterns_.back();
    p.prim = primitives_.back();
    ls_dir = p.prim.dir;

    patterns_.pop_back();
    primitives_.pop_back();

    // do fw
    pdmap = fwdmap;
    extractSegment(idx, lp, p, ls_dir);
    addPatternSegments(pat_seg_beg, point_seg_beg);
  }
};

}  // namespace lsfm
