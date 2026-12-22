//*****************************************************************************************
/// \copyright (c) 2016-2026 Manuel Lange & Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file StereoPointMatcher.hpp
/// @brief Stereo point matcher with geometric constraints.
/// Combines point filtering and matching for stereo reconstruction.

#pragma once

#include <lfd/FeatureMatcher.hpp>
#include <lfd/LRDescriptor.hpp>
#include <lfd/StereoPointFilter.hpp>

#include <limits>

namespace lsfm {


/// @brief Stereo point matcher combining filtering and descriptor matching.
/// Uses brute force matching with left-right consistency check
/// for stereo point correspondence.
/// @tparam FT Float type for computations
/// @tparam GV Geometric vector type (e.g., std::vector<cv::KeyPoint>)
/// @tparam descriptor_type Descriptor type (default: FdMat<FT>)
template <class FT, class GV, class descriptor_type = lsfm::FdMat<FT>>
class StereoPointMatcher : public OptionManager {
 public:
  typedef FT float_type;                                         ///< Float type used
  typedef GV geometric_vector;                                   ///< Geometric vector type
  typedef typename geometric_vector::value_type geometric_type;  ///< Geometric element type
  typedef std::vector<descriptor_type> descriptor_vector;        ///< Descriptor vector type
  typedef DescriptorMatch<FT> match_type;                        ///< Match result type
  typedef std::vector<match_type> match_vector;                  ///< Match result vector type


 private:
  FmBruteForce<FT, descriptor_type, match_type> bfm;  ///< Brute force matcher

  descriptor_vector dscLeft_;   ///< Left descriptors
  descriptor_vector dscRight_;  ///< Right descriptors
  std::vector<size_t> mLeft_;   ///< Left match counts
  std::vector<size_t> mRight_;  ///< Right match counts

  FT distTh_;  ///< Largest descriptor distance (0 = twice the mean)

 public:
  /// @brief Construct a stereo point matcher.
  /// @param height Image height (default: 1)
  /// @param maxDist Maximum distance in pixels (default: 10000)
  /// @param angleTh Angle threshold in degrees (default: 5)
  /// @param minYOverlap Minimum Y overlap ratio (default: 0.5)
  /// @param distTh Largest descriptor distance of a match, 0 = twice the mean distance (default: 0)
  /// @param r Radius for radius matching (default: 0)
  /// @param kk Number of nearest neighbors (default: 0)
  StereoPointMatcher(
      int height = 1, FT maxDist = 10000, FT angleTh = 5, FT minYOverlap = 0.5, FT distTh = 0, FT r = 0, int kk = 0)
      : bfm(r, kk), dscLeft_(), dscRight_(), mLeft_(), mRight_(), distTh_(distTh) {
    // kept for callers that pass them: the candidates come from the caller, so nothing here filters by them
    static_cast<void>(height);
    static_cast<void>(maxDist);
    static_cast<void>(angleTh);
    static_cast<void>(minYOverlap);
    CV_Assert(distTh_ >= 0);
    std::string type = (sizeof(float_type) > 4 ? "double" : "float");
    this->options_.push_back(
        OptionManager::OptionEntry("distTh", distTh, type, "Largest descriptor distance (0 = twice the mean)."));
  }

  /// @brief Match with pre-computed candidates and descriptors.
  /// @param left Left geometric features
  /// @param right Right geometric features
  /// @param candidates Pre-computed candidate matches
  /// @param dscL Left descriptors
  /// @param dscR Right descriptors
  /// @param matches Output verified matches
  void match(const geometric_vector& left,
             const geometric_vector& right,
             const match_vector& candidates,
             const descriptor_vector& dscL,
             const descriptor_vector& dscR,
             match_vector& matches) {
    // match_vector candidates;
    // slf.create(left, right, candidates);
    final(left, right, dscL, dscR, candidates, matches);
  }

  /// @brief Match with automatic stereo point filtering.
  /// Creates candidates using StereoPointFilter, then matches descriptors.
  /// @tparam SPF Stereo point filter type
  /// @param newGeometry Left/new geometric features
  /// @param previousGeometry Right/previous geometric features
  /// @param dscL Left descriptors
  /// @param dscR Right descriptors
  /// @param height Image height for filter
  /// @param matches Output verified matches
  template <class SPF = lsfm::StereoPointFilter<FT, std::vector<cv::KeyPoint>>>
  void match(const geometric_vector& newGeometry,
             const geometric_vector& previousGeometry,
             const descriptor_vector& dscL,
             const descriptor_vector& dscR,
             const int height,
             match_vector& matches) {
    SPF spf(height, height);
    std::vector<size_t> countsL, countsR;
    std::vector<DescriptorMatch<FT>> candidates;
    spf.create(newGeometry, previousGeometry, candidates, countsL, countsR);

    match(newGeometry, previousGeometry, candidates, dscL, dscR, matches);
  }

  /*
          void match(const geometric_vector& left, const geometric_vector& right, match_vector &matches) {
  //            CV_Assert(creatorL != 0 && creatorR != 0);
              if(left.size() <= 0 || right.size() <= 0)
                  return;
              match_vector candidates;
              //slf.create(left, right, candidates, mLeft_, mRight_);
  //            creatorL->createList(left, mLeft_,dscLeft_);
  //            creatorR->createList(right, mRight_, dscRight_);
              final(left, right, dscLeft_, dscRight_, candidates, matches);
          }
  */
  /*
         StereoPointFilter<FT,GV>& getFilter() {
             return slf;
         }
 */

  /// @brief Get the brute force matcher.
  /// @return Reference to the internal brute force matcher
  FmBruteForce<FT, descriptor_type, match_type>& getMatcher() { return bfm; }

  /// @brief Get left descriptors.
  /// @return Copy of the left descriptor vector
  descriptor_vector getDescriptorLeft() { return dscLeft_; }

  /// @brief Get right descriptors.
  /// @return Copy of the right descriptor vector
  descriptor_vector getDescriptorRight() { return dscRight_; }


 protected:
  /// @brief Perform final matching with left-right consistency check.
  /// Builds distance graph, sorts by match index, and applies L-R check.
  /// @param left Left geometric features
  /// @param right Right geometric features
  /// @param dscL Left descriptors
  /// @param dscR Right descriptors
  /// @param candidates Pre-filtered candidate matches
  /// @param matches Output verified matches
  void final(const geometric_vector& left,
             const geometric_vector& right,
             const descriptor_vector& dscL,
             const descriptor_vector& dscR,
             const match_vector& candidates,
             match_vector& matches) {
    static_cast<void>(left);
    static_cast<void>(right);
    bfm.trainMatches(dscL, dscR, candidates);

    const match_vector& candidatesL = bfm.graph().distances;
    const std::vector<size_t>& relationsL = bfm.graph().relations;

    match_vector candidatesR = candidatesL;
    std::vector<size_t> relationsR;

    size_t count = 0;
    size_t startL = 0;
    FT mean = 0;
    for_each(relationsL.begin() + 1, relationsL.end(), [&](size_t endL) {
      if (endL == startL) return;

      ++count;
      mean += candidatesL[startL].distance;
      startL = endL;
    });

    std::sort(candidatesR.begin(), candidatesR.end(),
              [](const match_type& fml, const match_type& fmr) { return fml.matchIdx < fmr.matchIdx; });

    relationsR.resize(dscR.size() + 1);
    relationsR[0] = 0;
    auto diter = candidatesR.begin();
    auto dend = diter;
    auto dbeg = diter;
    size_t idx = 0;

    for_each(candidatesR.begin(), candidatesR.end(), [&](const match_type& fm) {
      const size_t matchIdx = static_cast<size_t>(fm.matchIdx);
      if (idx != matchIdx) {
        if (diter != dend) {
          // sort by distance
          std::sort(diter, dend);
          relationsR[idx + 1] = static_cast<size_t>(dend - dbeg);
          mean += diter->distance;
          diter = dend;
          ++idx;
          ++count;
        }
        for (; idx < matchIdx; ++idx) relationsR[idx + 1] = relationsR[idx];
      }
      ++dend;
    });

    if (idx != dscR.size()) {
      if (diter != dend) {
        // sort by distance
        std::sort(diter, dend);
        relationsR[idx + 1] = static_cast<size_t>(dend - dbeg);
        mean += diter->distance;
        ++idx;
        ++count;
      }
      for (; idx < dscR.size(); ++idx) relationsR[idx + 1] = relationsR[idx];
    }

    mean /= static_cast<FT>(count);
    const FT limit = distTh_ > 0 ? distTh_ : 2 * mean;

    matches.reserve(candidatesL.size() / 10);
    startL = 0;
    for_each(relationsL.begin() + 1, relationsL.end(), [&](size_t endL) {
      size_t sizeL = endL - startL;
      if (sizeL == 0) return;

      const match_type& fmL = candidatesL[startL];

      // a candidate of the left side is one of the right side too, so its block is never empty
      const match_type& fmR = candidatesR[relationsR[static_cast<size_t>(fmL.matchIdx)]];

      // L-R-Check
      if (fmR.queryIdx == fmL.queryIdx && fmR.distance <= limit) {
        matches.push_back(fmL);
      }
      startL = endL;
    });
  }

  /// @brief Apply an option: distTh, the largest descriptor distance of a match.
  /// @param name Option name
  /// @param value New option value; one out of range is ignored
  void setOptionImpl(const std::string& name, double value) override {
    if (name == "distTh" && value >= 0 && value <= std::numeric_limits<FT>::max()) {
      distTh_ = static_cast<FT>(value);
      this->options_[0].value = distTh_;
    }
  }
};

}  // namespace lsfm
