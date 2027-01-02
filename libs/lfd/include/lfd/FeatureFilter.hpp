//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file FeatureFilter.hpp
/// @brief Feature matching and filtering classes and structures.
/// Provides basic feature match structures and filtering infrastructure for matching pairs.

#pragma once

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>

namespace lsfm {
// #define TRIM_2D_MATCHES

/// @brief Filter state enumeration for feature matches
enum {
  FS_NONE = 0,  ///< @brief No filter applied
  FS_MASKED
};  ///< Match has been filtered out (masked)

/// @brief Basic feature match structure template.
/// @tparam FT Float type for distance calculations
template <class FT>
struct FeatureMatch {
  /// @brief Construct a feature match.
  /// @param qi Query descriptor index (default: -1)
  /// @param mi Matched descriptor index (default: -1)
  /// @param fs Filter state enumeration (default: FS_NONE)
  FeatureMatch(int qi = -1, int mi = -1, int fs = FS_NONE) : queryIdx(qi), matchIdx(mi), filterState(fs) {}

  int queryIdx;     ///< @brief Query descriptor index
  int matchIdx;     ///< @brief Matched descriptor index
  int filterState;  ///< @brief Filter state (FS_NONE or FS_MASKED)
};

/// @brief Descriptor match structure with distance metric.
/// @tparam FT Float type for distance calculations
template <class FT>
struct DescriptorMatch : public FeatureMatch<FT> {
  /// @brief Construct a descriptor match with distance.
  /// @param qi Query descriptor index (default: -1)
  /// @param mi Matched descriptor index (default: -1)
  /// @param fs Filter state enumeration (default: FS_NONE)
  /// @param dst Distance between descriptors (default: max value)
  DescriptorMatch(int qi = -1, int mi = -1, int fs = FS_NONE, FT dst = std::numeric_limits<FT>::max())
      : FeatureMatch<FT>(qi, mi, fs), distance(dst) {}

  /// @brief Construct a descriptor match with indices and distance.
  /// @param qi Query descriptor index
  /// @param mi Matched descriptor index
  /// @param dst Distance between descriptors
  DescriptorMatch(int qi, int mi, FT dst) : FeatureMatch<FT>(qi, mi, FS_NONE), distance(dst) {}

  FT distance;  ///< @brief Distance between query descriptor and matched descriptor

  /// @brief Compare two descriptor matches by distance (ascending order).
  ///
  /// A distance that is no number comes after every number, which a sort needs to order the others. A fast-math build
  /// does not tell such a distance apart.
  /// @param m The other descriptor match
  /// @return True if this match's distance is less than m's distance
  inline bool operator<(const DescriptorMatch<FT>& m) const {
    return distance < m.distance || (std::isnan(m.distance) && !std::isnan(distance));
  }

  /// @brief Compare descriptor match distance with a threshold.
  /// @param f The distance threshold
  /// @return True if this match's distance is less than the threshold
  inline bool operator<(const FT& f) const { return distance < f; }
};


/// @brief Base class for feature match filtering.
/// Provides interface for filtering matches and support for mask-based operations.
/// Can be applied during matching to filter candidates while building match vectors.
/// @tparam FT Float type for distance calculations
template <class FT>
class FeatureFilter {
 public:
  /// @brief Float type alias
  typedef FT float_type;

  virtual ~FeatureFilter() {}

  /// @brief Check if a feature match should be filtered out.
  /// @param lfIdx Left feature index
  /// @param rfIdx Right feature index
  /// @return True if the match should be filtered out, false otherwise
  virtual bool filter(int lfIdx, int rfIdx) const = 0;

  /// @brief Apply filter to a single match and update its filter state.
  /// Sets filter state to FS_MASKED if the match should be filtered.
  /// @param fm Reference to the feature match to filter
  inline void filter(FeatureMatch<FT>& fm) const {
    if (fm.filterState == FS_MASKED || this->filter(fm.queryIdx, fm.matchIdx)) fm.filterState = FS_MASKED;
  }

  /// @brief Apply filter to a vector or list of matches.
  /// Updates filter state for all matches in the container.
  /// @tparam FMV Feature match vector type
  /// @param matches Reference to the matches container
  template <class FMV>
  void filterList(FMV& matches) const {
    for_each(matches.begin(), matches.end(), [this](FeatureMatch<FT>& fm) { this->filter(fm); });
  }

  /// @brief Filter matches and store unfiltered results in output container.
  /// Preserves ordering and skips filtered (masked) matches.
  /// @tparam FMV Feature match vector type
  /// @param matches Input matches vector, which stays as it is
  /// @param out Output container for unfiltered matches, not the input itself
  template <class FMV>
  void filterList(const FMV& matches, FMV& out) const {
    out.clear();
    out.reserve(matches.size());
    for (const auto& fm : matches) {
      if (fm.filterState != FS_MASKED && !this->filter(fm.queryIdx, fm.matchIdx)) out.push_back(fm);
    }
  }

  /// @brief Create a match set by applying filter.
  /// Generates all pairs (lIdx, rIdx) for 0 <= lIdx < lSize, 0 <= rIdx < rSize
  /// where filter(lIdx, rIdx) returns false.
  /// @tparam FMV Feature match vector type
  /// @param lSize Size of left feature set
  /// @param rSize Size of right feature set
  /// @param matches Output container for generated matches
  template <class FMV>
  void create(size_t lSize, size_t rSize, FMV& matches) const {
    createDetail(lSize, rSize, matches,
                 static_cast<typename std::iterator_traits<typename FMV::iterator>::iterator_category*>(nullptr));
  }

  /// @brief Create match set with mask vectors.
  /// Generates matches and inverted mask vectors (!=0 means not masked, ==0 means masked).
  /// Counts number of non-filtered matches for each feature.
  /// @tparam FMV Feature match vector type
  /// @tparam MV Mask vector type
  /// @param lSize Size of left feature set
  /// @param rSize Size of right feature set
  /// @param matches Output container for generated matches
  /// @param lm Output left mask vector (1 per valid match for this left feature, 0 otherwise)
  /// @param rm Output right mask vector (1 per valid match for this right feature, 0 otherwise)
  template <class FMV, class MV>
  void create(size_t lSize, size_t rSize, FMV& matches, MV& lm, MV& rm) const {
    createDetail(lSize, rSize, matches, lm, rm,
                 static_cast<typename std::iterator_traits<typename FMV::iterator>::iterator_category*>(nullptr));
  }


  /// @brief Generate mask vectors indicating valid matches.
  /// Creates inverted masks (!=0 means not masked, ==0 means masked).
  /// Counts number of non-filtered matches for each feature.
  /// @tparam MV Mask vector type
  /// @param lSize Size of left feature set
  /// @param rSize Size of right feature set
  /// @param lm Output left mask vector
  /// @param rm Output right mask vector
  template <class MV>
  inline void mask(size_t lSize, size_t rSize, MV& lm, MV& rm) const {
    lm.resize(lSize, 0);
    rm.resize(rSize, 0);
    auto lmIter = lm.begin();
    for (size_t i = 0; i != lSize; ++i, ++lmIter) {
      auto rmIter = rm.begin();
      for (size_t j = 0; j != rSize; ++j, ++rmIter) {
        if (!this->filter(static_cast<int>(i), static_cast<int>(j))) {
          ++(*lmIter);
          ++(*rmIter);
        }
      }
    }
  }

 private:
  /// @brief Helper for creating match set with forward iterators.
  /// @tparam FMV Feature match vector type
  /// @param lSize Size of left feature set
  /// @param rSize Size of right feature set
  /// @param matches Output container, cleared first
  template <class FMV>
  inline void createDetail(size_t lSize, size_t rSize, FMV& matches, std::forward_iterator_tag*) const {
    matches.clear();
    for (size_t i = 0; i != lSize; ++i) {
      for (size_t j = 0; j != rSize; ++j) {
        if (!this->filter(i, j)) matches.push_back(typename FMV::value_type(i, j));
      }
    }
  }

  /// @brief Helper for creating match set with random access iterators.
  /// Reserves space to improve performance.
  /// @tparam FMV Feature match vector type
  /// @param lSize Size of left feature set
  /// @param rSize Size of right feature set
  /// @param matches Output container, cleared first
  template <class FMV>
  inline void createDetail(size_t lSize, size_t rSize, FMV& matches, std::random_access_iterator_tag*) const {
    matches.clear();
    matches.reserve(lSize * rSize / 10);
    for (size_t i = 0; i != lSize; ++i) {
      for (size_t j = 0; j != rSize; ++j) {
        if (!this->filter(static_cast<int>(i), static_cast<int>(j)))
          matches.push_back(typename FMV::value_type(static_cast<int>(i), static_cast<int>(j)));
      }
    }
  }

  /// @brief Helper for creating match set with masks and forward iterators.
  /// @tparam FMV Feature match vector type
  /// @tparam MV Mask vector type
  /// @param lSize Size of left feature set
  /// @param rSize Size of right feature set
  /// @param matches Output container, cleared first
  /// @param lm Left mask, resized to @p lSize; counts the matches of each left feature
  /// @param rm Right mask, resized to @p rSize; counts the matches of each right feature
  template <class FMV, class MV>
  inline void createDetail(size_t lSize, size_t rSize, FMV& matches, MV& lm, MV& rm, std::forward_iterator_tag*) const {
    lm.resize(lSize, 0);
    rm.resize(rSize, 0);
    matches.clear();
    auto lmIter = lm.begin();
    for (size_t i = 0; i != lSize; ++i, ++lmIter) {
      auto rmIter = rm.begin();
      for (size_t j = 0; j != rSize; ++j, ++rmIter) {
        if (!this->filter(i, j)) {
          matches.push_back(typename FMV::value_type(i, j));
          ++(*lmIter);
          ++(*rmIter);
        }
      }
    }
  }

  /// @brief Helper for creating match set with masks and random access iterators.
  /// Reserves space to improve performance.
  /// @tparam FMV Feature match vector type
  /// @tparam MV Mask vector type
  /// @param lSize Size of left feature set
  /// @param rSize Size of right feature set
  /// @param matches Output container, cleared first
  /// @param lm Left mask, resized to @p lSize; counts the matches of each left feature
  /// @param rm Right mask, resized to @p rSize; counts the matches of each right feature
  template <class FMV, class MV>
  inline void createDetail(
      size_t lSize, size_t rSize, FMV& matches, MV& lm, MV& rm, std::random_access_iterator_tag*) const {
    lm.resize(lSize, 0);
    rm.resize(rSize, 0);
    matches.clear();
    matches.reserve(rSize * lSize / 10);
    auto lmIter = lm.begin();
    for (size_t i = 0; i != lSize; ++i, ++lmIter) {
      auto rmIter = rm.begin();
      for (size_t j = 0; j != rSize; ++j, ++rmIter) {
        if (!this->filter(static_cast<int>(i), static_cast<int>(j))) {
          matches.push_back(typename FMV::value_type(static_cast<int>(i), static_cast<int>(j)));
          ++(*lmIter);
          ++(*rmIter);
        }
      }
    }
  }
};

}  // namespace lsfm
