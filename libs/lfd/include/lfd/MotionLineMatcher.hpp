//*****************************************************************************************
/// \copyright (c) 2016-2026 Manuel Lange & Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file MotionLineMatcher.hpp
/// @brief Motion-based matcher for temporal line correspondence.
/// Combines line filtering and matching for motion estimation between frames.

#pragma once

#include <lfd/FeatureMatcher.hpp>
#include <lfd/LRDescriptor.hpp>
#include <lfd/MotionLineFilter.hpp>

#include <algorithm>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace lsfm {


/// @brief Motion-based line matcher combining filtering and descriptor matching.
/// Uses MotionLineFilter for candidate generation and FmBruteForce for
/// descriptor-based matching with left-right consistency check.
/// @tparam FT Float type for computations
/// @tparam GV Geometric vector type (default: std::vector<LineSegment<FT>>)
/// @tparam DC Descriptor creator type (default: FdcGenericLR with GchGradImgInterpolate)
template <class FT,
          class GV = std::vector<LineSegment<FT>>,
          class DC = FdcGenericLR<FT, typename GV::value_type, GchGradImgInterpolate<FT>>>
class MotionLineMatcher : public OptionManager {
 public:
  typedef FT float_type;                                                 ///< Float type used
  typedef GV geometric_vector;                                           ///< Geometric vector type
  typedef typename geometric_vector::value_type geometric_type;          ///< Geometric element type
  typedef DC descriptor_creator;                                         ///< Descriptor creator type
  typedef typename descriptor_creator::descriptor_type descriptor_type;  ///< Descriptor type
  typedef std::vector<descriptor_type> descriptor_vector;                ///< Descriptor vector type
  typedef DescriptorMatch<FT> match_type;                                ///< Match result type
  typedef std::vector<match_type> match_vector;                          ///< Match result vector type


 private:
  MotionLineFilter<FT, GV> mlf;                                  ///< Motion line filter for candidates
  FmBruteForce<FT, descriptor_type, match_type> bfm;             ///< Brute force matcher
  descriptor_creator *creatorL, *creatorR;                       ///< Raw descriptor creator pointers
  typename descriptor_creator::FdcPtr creatorLPtr, creatorRPtr;  ///< Owned descriptor creator pointers
  descriptor_vector dscLeft_;                                    ///< New frame descriptors
  descriptor_vector dscRight_;                                   ///< Previous frame descriptors
  std::vector<size_t> mLeft_;                                    ///< New frame match counts
  std::vector<size_t> mRight_;                                   ///< Previous frame match counts
  FT distTh_;                                                    ///< Largest distance in pixels, applied by the filter

 public:
  typedef typename descriptor_creator::FdcPtr FdcPtr;  ///< Descriptor creator pointer type

  /// @brief Construct with reference descriptor creators.
  /// @param cL New frame descriptor creator (not owned)
  /// @param cR Previous frame descriptor creator (not owned)
  /// @param width Image width
  /// @param height Image height
  /// @param angleTh Angle threshold in degrees
  /// @param distTh Largest distance in pixels of a line from its moved predecessor (0 = no limit)
  /// @param r Radius for radius matching
  /// @param kk Number of nearest neighbors
  MotionLineMatcher(descriptor_creator& cL,
                    descriptor_creator& cR,
                    int width = 0,
                    int height = 0,
                    FT angleTh = 5,
                    FT distTh = 1000,
                    FT r = 0,
                    int kk = 0)
      : mlf(distTh, angleTh, width, height),
        bfm(r, kk),
        creatorL(&cL),
        creatorR(&cR),
        creatorLPtr(),
        creatorRPtr(),
        dscLeft_(),
        dscRight_(),
        mLeft_(),
        mRight_(),
        distTh_(distTh) {
    CV_Assert(distTh_ >= 0);
    std::string type = (sizeof(float_type) > 4 ? "double" : "float");
    this->options_.push_back(
        OptionManager::OptionEntry("distTh", distTh, type, "Largest distance in pixels (0 = no limit)."));
  }

  /// @brief Construct with shared pointer descriptor creators.
  /// @param cL New frame descriptor creator (shared ownership)
  /// @param cR Previous frame descriptor creator (shared ownership)
  /// @param width Image width
  /// @param height Image height
  /// @param angleTh Angle threshold in degrees
  /// @param distTh Largest distance in pixels of a line from its moved predecessor (0 = no limit)
  /// @param r Radius for radius matching
  /// @param kk Number of nearest neighbors
  MotionLineMatcher(const FdcPtr& cL = FdcPtr(),
                    const FdcPtr& cR = FdcPtr(),
                    int width = 0,
                    int height = 0,
                    FT angleTh = 5,
                    FT distTh = 1000,
                    FT r = 0,
                    int kk = 0)
      : mlf(distTh, angleTh, width, height),
        bfm(r, kk),
        creatorL(nullptr),
        creatorR(nullptr),
        creatorLPtr(cL),
        creatorRPtr(cR),
        dscLeft_(),
        dscRight_(),
        mLeft_(),
        mRight_(),
        distTh_(distTh) {
    if (!creatorLPtr.empty())
      creatorL = dynamic_cast<descriptor_creator*>(creatorLPtr.operator->());  // make it compatible with cv2 and 3
    if (!creatorRPtr.empty()) creatorR = dynamic_cast<descriptor_creator*>(creatorRPtr.operator->());

    CV_Assert(distTh_ >= 0);
    std::string type = (sizeof(float_type) > 4 ? "double" : "float");
    this->options_.push_back(
        OptionManager::OptionEntry("distTh", distTh, type, "Largest distance in pixels (0 = no limit)."));
  }

  /// @brief Copy constructor; the copy uses the same descriptor creators.
  MotionLineMatcher(const MotionLineMatcher&) = default;

  /// @brief Copy assignment; the copy uses the same descriptor creators.
  /// @return Reference to this matcher
  MotionLineMatcher& operator=(const MotionLineMatcher&) = default;

  /// @brief Match with pre-computed descriptors and average motion estimate.
  /// @param newLines Current frame lines
  /// @param previousLines Previous frame lines
  /// @param avgMotion Average 2D motion estimate (dx, dy)
  /// @param dscL Current frame descriptors
  /// @param dscR Previous frame descriptors
  /// @param matches Output verified matches
  void match(const geometric_vector& newLines,
             const geometric_vector& previousLines,
             std::pair<FT, FT> avgMotion,
             const descriptor_vector& dscL,
             const descriptor_vector& dscR,
             match_vector& matches) {
    match_vector candidates;
    mlf.create(newLines, previousLines, avgMotion, candidates, mLeft_, mRight_);
    final(newLines, previousLines, dscL, dscR, candidates, matches);
  }

  /// @brief Match with automatic descriptor creation.
  /// Creates candidates, computes descriptors, and performs matching.
  /// @param newLines Current frame lines
  /// @param previousLines Previous frame lines
  /// @param avgMotion Average 2D motion estimate (dx, dy)
  /// @param matches Output verified matches
  void match(const geometric_vector& newLines,
             const geometric_vector& previousLines,
             std::pair<FT, FT> avgMotion,
             match_vector& matches) {
    CV_Assert(creatorL != nullptr && creatorR != nullptr);
    if (newLines.empty() || previousLines.empty()) return;
    match_vector candidates;
    mlf.create(newLines, previousLines, avgMotion, candidates, mLeft_, mRight_);
    creatorL->createList(newLines, mLeft_, dscLeft_);
    creatorR->createList(previousLines, mRight_, dscRight_);
    final(newLines, previousLines, dscLeft_, dscRight_, candidates, matches);
  }

  /// @brief Get the motion line filter.
  /// @return Reference to the internal filter
  MotionLineFilter<FT, GV>& getFilter() { return mlf; }

  /// @brief Get the brute force matcher.
  /// @return Reference to the internal matcher
  FmBruteForce<FT, descriptor_type, match_type>& getMatcher() { return bfm; }

  /// @brief Get current frame descriptors.
  /// @return Const reference to new frame descriptors
  const descriptor_vector& getDscNew() const { return dscLeft_; }

  /// @brief Get previous frame descriptors.
  /// @return Const reference to previous frame descriptors
  const descriptor_vector& getDscPrev() const { return dscRight_; }


 protected:
  /// @brief Perform final matching with left-right consistency check.
  /// Uses statistical thresholding (mean distance) for validation.
  /// @param newLines Current frame lines
  /// @param previousLines Previous frame lines
  /// @param dscN Current frame descriptors
  /// @param dscP Previous frame descriptors
  /// @param candidates Pre-filtered candidate matches
  /// @param matches Output verified matches
  void final(const geometric_vector& newLines,
             const geometric_vector& previousLines,
             const descriptor_vector& dscN,
             const descriptor_vector& dscP,
             const match_vector& candidates,
             match_vector& matches) {
    // query Index -> newLines; match Index -> previousLines
    static_cast<void>(newLines);

    bfm.trainMatches(dscN, dscP, candidates);

    const match_vector& candidatesNew = bfm.graph().distances;
    const std::vector<size_t>& relationsNew = bfm.graph().relations;

    match_vector candidatesPrev = candidatesNew;
    std::vector<size_t> relationsPrev;

    // sort by matchIdx
    std::sort(candidatesPrev.begin(), candidatesPrev.end(),
              [](const match_type& fmn, const match_type& fmp) { return fmn.matchIdx < fmp.matchIdx; });

    size_t count = 0;
    relationsPrev.resize(previousLines.size() + 1);
    relationsPrev[0] = 0;
    auto diter = candidatesPrev.begin();
    auto dend = diter;
    auto dbeg = diter;
    size_t idx = 0;
    FT mean = 0;
    FT valSum = 0;

    // sort each block of candidates by distance
    for_each(candidatesPrev.begin(), candidatesPrev.end(), [&](const match_type& fm) {
      const size_t matchIdx = static_cast<size_t>(fm.matchIdx);
      if (idx != matchIdx) {
        if (diter != dend) {
          // sort by distance
          std::sort(diter, dend);
          relationsPrev[idx + 1] = static_cast<size_t>(dend - dbeg);
          valSum += diter->distance;
          diter = dend;
          ++idx;
          ++count;
        }
        for (; idx < matchIdx; ++idx) relationsPrev[idx + 1] = relationsPrev[idx];
      }
      ++dend;
    });


    if (idx != previousLines.size()) {
      if (diter != dend) {
        // sort by distance
        std::sort(diter, dend);
        relationsPrev[idx + 1] = static_cast<size_t>(dend - dbeg);
        valSum += diter->distance;
        ++idx;
        ++count;
      }
      for (; idx < previousLines.size(); ++idx) relationsPrev[idx + 1] = relationsPrev[idx];
    }

    if (count > 0) mean = valSum / static_cast<FT>(count);

    matches.reserve(candidatesNew.size() / 10);
    size_t startN = 0;
    for_each(relationsNew.begin() + 1, relationsNew.end(), [&](size_t endN) {
      size_t sizeN = endN - startN;
      if (sizeN == 0) return;

      const match_type& fmN = candidatesNew[startN];

      const size_t matchIdx = static_cast<size_t>(fmN.matchIdx);
      size_t startP = relationsPrev[matchIdx];
      size_t sizeP = relationsPrev[matchIdx + 1] - startP;

      if (sizeP == 0) return;

      const match_type& fmP = candidatesPrev[startP];

      // L-R-Check    TODO: Check if mean is a good value
      if (fmP.queryIdx == fmN.queryIdx && fmP.distance <= mean) {
        matches.push_back(fmN);
      }

      startN = endN;
    });
  }

  /// @brief Apply an option: distTh, the largest distance in pixels, which the filter applies.
  /// @param name Option name
  /// @param value New option value; one out of range is ignored
  void setOptionImpl(const std::string& name, double value) override {
    if (name == "distTh" && value >= 0 && value <= std::numeric_limits<FT>::max()) {
      distTh_ = static_cast<FT>(value);
      this->options_[0].value = distTh_;
      // the filter takes the same threshold in the constructor
      mlf.setOption("maxPixelDist", value);
    }
  }
};

}  // namespace lsfm
