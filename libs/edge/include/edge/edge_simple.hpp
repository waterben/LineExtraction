//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file edge_simple.hpp
/// @brief Simple edge segment detector with basic linking strategy.
/// Provides a lightweight edge segment detection implementation without advanced
/// optimization techniques, suitable for quick edge tracing and segment extraction.

#pragma once

#include <edge/edge_segment.hpp>

#include <cstddef>

namespace lsfm {

/// @brief Simple Edge Segment Detector.
/// Basic implementation of edge segment detection that links edgels into connected
/// segments using simple neighborhood tracing without continuity optimization.
/// @tparam MT Magnitude data type (typically float or uchar)
/// @tparam NUM_DIR Number of directions to consider (4 or 8)
template <class MT, int NUM_DIR = 8>
class EsdSimple : public EsdBase<MT, index_type> {
  cv::Mat dir_{};
  char* pdir_{nullptr};

#ifdef DRAW_MODE
  cv::Mat draw{};
  cv::Vec3b col{};
#endif

  int dmapStore_[20]{};

  const int* dmap{nullptr};
  const int* pdmap{nullptr};
  const int* rvdmap{nullptr};
  const int* fwdmap{nullptr};
  const MT* pmag_{nullptr};

  int min_pix_{};

  using EsdBase<MT, index_type>::points_;
  using EsdBase<MT, index_type>::segments_;

 public:
  /// @brief Construct a simple edge segment detector.
  /// @param minPix A segment is kept only if it has more than this many pixels (default: 10)
  EsdSimple(int minPix = 10) : EsdBase<MT, index_type>(), min_pix_(minPix) {
    dmap = &dmapStore_[8];

    rvdmap = dmap - 4;
    fwdmap = dmap;

    this->add("edge_min_pixels", std::bind(&EsdSimple<MT, NUM_DIR>::valueMinPixels, this, std::placeholders::_1),
              "Minimal number of support pixels.");
  }

  EsdSimple(const EsdSimple&) = delete;
  EsdSimple& operator=(const EsdSimple&) = delete;

  /// @brief Get or set minimum pixels parameter via value interface.
  /// @param mp Value object containing the new minimum pixels count (optional)
  /// @return Current minimum pixels value
  Value valueMinPixels(const Value& mp = Value::NAV()) {
    if (mp.type()) minPixels(mp.getInt());
    return min_pix_;
  }

  /// @brief Get the minimum number of pixels for a valid segment.
  /// @return Minimum pixel count threshold
  int minPixels() const { return min_pix_; }

  /// @brief Set the minimum number of pixels for a valid segment.
  /// @param mp New minimum pixel count threshold
  void minPixels(int mp) { min_pix_ = mp; }

  using EsdBase<MT, index_type>::detect;

  /// @brief Detect edge segments from edge pixels and direction map.
  /// Traces connected edges starting from seed points, building segments of linked edgels.
  /// @param dir Direction map (CV_8S, continuous), negative where there is no edge pixel. The border pixels are
  /// not traced
  /// @param mag Magnitude map with elements of type MT
  /// @param seeds Vector of edgel indices (indices into flattened image) to start tracing from
  void detect(const cv::Mat& dir, const cv::Mat& mag, const IndexVector& seeds) {
    points_.clear();
    points_.reserve(seeds.size() * 3);
    segments_.clear();
    segments_.reserve(seeds.size() / 2);
    dir_ = dir.clone();
    // The tracing reads the neighbors of a pixel without a range check, so no pixel on the border is an edge pixel.
    if (!dir_.empty()) {
      dir_.row(0).setTo(-1);
      dir_.row(dir_.rows - 1).setTo(-1);
      dir_.col(0).setTo(-1);
      dir_.col(dir_.cols - 1).setTo(-1);
    }
    pdir_ = dir_.ptr<char>();
    pmag_ = mag.ptr<MT>();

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


    for_each(seeds.begin(), seeds.end(), [&](index_type idx) {
      char direction = pdir_[idx];
      if (direction < 0) return;

      size_t seg_beg = points_.size(), seg_end = points_.size();
#ifdef DRAW_MODE
      cv::RNG& rng = cv::theRNG();
      col = cv::Vec3b(20 + rng.uniform(0, 225), 20 + rng.uniform(0, 225), 20 + rng.uniform(0, 225));
#endif

      // check for fw points
      pdmap = fwdmap;
      if (!findAdjacent(idx)) {
        // no fw points found, do rv search
        pdmap = rvdmap;
        extractSegment(idx);
        seg_end = this->points_.size();
        if (seg_end - seg_beg > static_cast<size_t>(min_pix_))
          segments_.push_back(EdgeSegment(seg_beg, seg_end, ES_REVERSE));
        return;
      }

      // check for rv points
      pdmap = rvdmap;
      index_type ridx = findAdjacent(idx);

      if (!ridx) {
        // if no rv points found, do fw search
        pdmap = fwdmap;
        extractSegment(idx);
        seg_end = this->points_.size();
        if (seg_end - seg_beg > static_cast<size_t>(min_pix_)) segments_.push_back(EdgeSegment(seg_beg, seg_end));
        return;
      }

      // do rv first
      extractSegment(ridx);

      // closed check
      if (this->points_.back() == idx) {
        seg_end = this->points_.size();
        if (seg_end - seg_beg > static_cast<size_t>(min_pix_))
          segments_.push_back(EdgeSegment(seg_beg, seg_end, ES_REVERSE | ES_CLOSED));
        return;
      }

      std::reverse(this->points_.begin() + static_cast<typename std::vector<index_type>::difference_type>(seg_beg),
                   this->points_.end());

      // do fw
      pdmap = fwdmap;
      extractSegment(idx);
      seg_end = this->points_.size();
      if (seg_end - seg_beg > static_cast<size_t>(min_pix_)) segments_.push_back(EdgeSegment(seg_beg, seg_end));
    });
  }

  /// @brief Get the name of this detector.
  ///
  /// @return "simple"
  std::string name() const { return "simple"; }

 private:
  /// @brief Check if an adjacent pixel exists in the specified direction.
  /// Validates that the adjacent pixel has not been used yet (pdir >= 0) and
  /// that its edge direction is compatible (within +/-1 of current direction).
  /// @param idx Current pixel index in linear storage
  /// @param dir Desired movement direction (0-7 for 8-connected or 0-3 for 4-connected)
  /// @return Adjacent pixel index if valid, 0 otherwise
  inline index_type checkAdjacent(index_type idx, char dir) {
    const int dirIndex = directionIndex(dir);
    const ptrdiff_t offset = pdmap[dirIndex];
    index_type nidx = static_cast<index_type>(static_cast<ptrdiff_t>(idx) + offset);
    char ndir = pdir_[nidx];
    // is pixel already used / not set and direction is -+1
    if (ndir < 0 || absDiff<NUM_DIR>(dir - ndir) > 1) return 0;
    return nidx;
  }

#ifndef NO_EDGE_THICK_CHECK

  /// @brief Mark perpendicular neighbors as used to prevent thick line artifacts.
  /// When edge directions are diagonal (odd), marks the two orthogonal neighbors
  /// as used (pdir = -3) to suppress spurious parallel edges.
  /// @param idx Current pixel index
  /// @param dir Direction offset to check perpendicular pixels
  inline void checkThick(index_type idx, char dir) {
    const int dirIndex = directionIndex(dir);
    const ptrdiff_t offset = pdmap[dirIndex];
    index_type nidx = static_cast<index_type>(static_cast<ptrdiff_t>(idx) + offset);
    if (pdir_[nidx] < 0) return;
    pdir_[nidx] = -3;
  }

#  ifndef NO_GRADIENT_MAX_CHECK
  /// @brief Find next pixel in neighboring directions (±1) with gradient magnitude check.
  /// Searches left (dir-1) and right (dir+1) of current direction, selecting the
  /// neighbor with highest magnitude. Marks unused perpendicular pixel as thick.
  /// @param idx Current pixel index
  /// @param dir Current edge direction
  /// @return Adjacent pixel index with maximum magnitude, or 0 if none valid
  index_type findNear(index_type idx, char dir) {
    index_type nidxp = checkAdjacent(idx, dir + 1);
    index_type nidxn = checkAdjacent(idx, dir - 1);
    if (nidxp == 0) {
      if (nidxn == 0) return 0;
      dir -= 2;
      nidxp = nidxn;
    } else if (nidxn == 0) {
      dir += 2;
    } else {
      if (pmag_[nidxn] > pmag_[nidxp]) {
        dir -= 2;
        nidxp = nidxn;
      } else
        dir += 2;
    }

    checkThick(idx, dir);
    return nidxp;
  }
#  else
  /// @brief Find next pixel in neighboring directions (±1) without gradient magnitude check.
  /// Searches left (dir-1) and right (dir+1) of current direction, returning first valid match.
  /// @param idx Current pixel index
  /// @param dir Current edge direction
  /// @return Adjacent pixel index in priority order: left, then right, or 0 if none valid
  index_type findNear(index_type idx, char dir) {
    index_type nidx = checkAdjacent(idx, dir + 1);
    if (nidx) {
      checkThick(idx, dir + 2);
      return nidx;
    }
    nidx = checkAdjacent(idx, dir - 1);
    if (nidx) checkThick(idx, dir - 2);
    return nidx;
  }
#  endif

  /// @brief Find the next adjacent pixel in current segment traversal.
  /// First tries checkAdjacent in the primary direction, then falls back to
  /// findNear for diagonal or ambiguous cases. Handles thick line suppression.
  /// @param idx Current pixel index
  /// @return Index of next pixel in segment chain, or 0 if segment ends
  inline index_type findAdjacent(index_type idx) {
    char dir = pdir_[idx];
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
  /// @brief Find next pixel without thick line checking but with magnitude validation.
  /// Searches left (dir-1) and right (dir+1) directions, selecting max gradient magnitude.
  /// Used when NO_EDGE_THICK_CHECK is disabled.
  /// @param idx Current pixel index
  /// @param dir Current edge direction
  /// @return Adjacent pixel with maximum magnitude, or 0 if none valid
  index_type findNear(index_type idx, char dir) {
    index_type nidxp = checkAdjacent(idx, dir + 1);
    index_type nidxn = checkAdjacent(idx, dir - 1);
    return nidxp == 0 ? nidxn : nidxn == 0 ? nidxp : pmag_[nidxn] > pmag_[nidxp] ? nidxn : nidxp;
  };
#  else
  /// @brief Find next pixel without thick checking or magnitude validation.
  /// Simplest variant - just searches left and right directions sequentially.
  /// @param idx Current pixel index
  /// @param dir Current edge direction
  /// @return First valid adjacent pixel found, or 0 if none
  index_type findNear(index_type idx, char dir) {
    index_type nidx = checkAdjacent(idx, dir + 1);
    return nidx ? nidx : checkAdjacent(idx, dir - 1);
  };
#  endif

  /// @brief Find next adjacent pixel without thick line checking.
  /// Tries direct continuation first, then falls back to neighboring directions.
  /// @param idx Current pixel index
  /// @return Index of next pixel in segment chain, or 0 if segment ends
  inline index_type findAdjacent(index_type idx) {
    char dir = pdir_[idx];
    index_type nidx = checkAdjacent(idx, dir);
    return nidx ? nidx : findNear(idx, dir);
  }
#endif

  void extractSegment(index_type idx) {
    index_type tmp;
    while (idx) {
#ifdef DRAW_MODE
      draw.ptr<cv::Vec3b>()[idx] = col;
      cv::imshow("draw", draw);
      cv::waitKey(1);
#endif
      points_.push_back(idx);
      tmp = idx;
      idx = findAdjacent(idx);
      pdir_[tmp] = -2;
    }
  }
};

}  // namespace lsfm
