//*****************************************************************************************
/// \copyright (c) 2016-2026 Manuel Lange & Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file lineMatching.hpp
/// @brief Free functions for line matching and filtering operations.
/// Provides standalone utilities for processing line matches and features.

#pragma once

#include <opencv2/features2d.hpp>
#include <opencv2/highgui/highgui.hpp>

#include <iostream>
// #include <lsd/lsd_el.hpp>
#include <geometry/base.hpp>
#include <geometry/draw.hpp>
#include <lsd/lsd_cc.hpp>
// #include "../slam/slamDataModel.hpp"
// #include "../slam/pose_estimator.hpp"

#include <opencv2/line_descriptor/descriptor.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#define MATCHES_DIST_THRESHOLD_LM 75  // 25

namespace lsfm {

/// @brief Convert a vector of LineSegment objects to a vector of KeyLine objects.
/// @tparam FT Floating-point type for line segment coordinates
/// @param lines0 Input vector of line segments to convert
/// @param cam0gray Grayscale image used for determining image dimensions
/// @param octave Octave level for the KeyLine (default: 0)
/// @return Vector of KeyLine objects corresponding to the input line segments
template <class FT>
std::vector<cv::line_descriptor::KeyLine> lineSegment2KeyLine(const std::vector<LineSegment<FT>>& lines0,
                                                              const cv::Mat& cam0gray,
                                                              int octave = 0) {
  std::vector<cv::line_descriptor::KeyLine> klV0;
  klV0.reserve(lines0.size());
  for (size_t i = 0; i < lines0.size(); ++i) {
    klV0.push_back(lineSegment2KeyLine(lines0[i], cam0gray, static_cast<int>(i), octave));
  }
  return klV0;
}

/// @brief Convert a single LineSegment to a KeyLine using image dimensions.
/// @tparam FT Floating-point type for line segment coordinates
/// @param ls Input line segment to convert
/// @param img Image used to determine the maximum dimension
/// @param classId Class identifier for the KeyLine (default: 0)
/// @param octave Octave level for the KeyLine (default: 0)
/// @return KeyLine representation of the input line segment
template <class FT>
cv::line_descriptor::KeyLine lineSegment2KeyLine(const LineSegment<FT>& ls,
                                                 const cv::Mat& img,
                                                 int classId = 0,
                                                 int octave = 0) {
  int imgMaxSize = std::max(img.size().width, img.size().height);
  return lineSegment2KeyLine(ls, imgMaxSize, classId, octave);
}

/// @brief Convert a LineSegment to a KeyLine using a precomputed maximum image dimension.
/// @warning The sign of the angle may sometimes be incorrect.
/// @tparam FT Floating-point type for line segment coordinates
/// @param ls Input line segment to convert
/// @param imgMaxSize Maximum dimension (width or height) of the source image
/// @param classId Class identifier for the KeyLine (default: 0)
/// @param octave Octave level for the KeyLine (default: 0)
/// @return KeyLine representation of the input line segment
template <class FT>
cv::line_descriptor::KeyLine lineSegment2KeyLine(const LineSegment<FT>& ls,
                                                 const int& imgMaxSize,
                                                 int classId = 0,
                                                 int octave = 0) {
  cv::line_descriptor::KeyLine kl;

  kl.startPointX = static_cast<float>(ls.startPoint().x());
  kl.startPointY = static_cast<float>(ls.startPoint().y());
  kl.endPointX = static_cast<float>(ls.endPoint().x());
  kl.endPointY = static_cast<float>(ls.endPoint().y());
  kl.sPointInOctaveX = static_cast<float>(ls.startPoint().x());
  kl.sPointInOctaveY = static_cast<float>(ls.startPoint().y());
  kl.ePointInOctaveX = static_cast<float>(ls.endPoint().x());
  kl.ePointInOctaveY = static_cast<float>(ls.endPoint().y());

  kl.angle = static_cast<float>(ls.angle());
  kl.octave = octave;
  kl.class_id = classId;
  kl.lineLength = static_cast<float>(ls.length());
  kl.pt = cv::Point2f(static_cast<float>(ls.centerPoint().x()), static_cast<float>(ls.centerPoint().y()));
  kl.response = static_cast<float>(ls.length() / static_cast<FT>(imgMaxSize));
  kl.size = static_cast<float>(std::abs(ls.startPoint().x() - ls.endPoint().x()) *
                               std::abs(ls.startPoint().y() - ls.endPoint().y()));

  kl.numOfPixels = static_cast<int>(std::ceil(ls.length()));

  return kl;
}

/// @brief Convert a single KeyLine to a LineSegment.
/// @tparam FType Floating-point type for the output line segment coordinates
/// @param kl Input KeyLine to convert
/// @return LineSegment representation of the input KeyLine
template <class FType>
LineSegment<FType> keyLine2LineSegment(const cv::line_descriptor::KeyLine& kl) {
  return LineSegment<FType>(kl.getStartPoint(), kl.getEndPoint(), kl.octave);
}


/// @brief Convert a vector of KeyLine objects to a vector of LineSegment objects.
/// @tparam FType Floating-point type for the output line segment coordinates
/// @param klV Input vector of KeyLine objects to convert
/// @return Vector of LineSegment objects corresponding to the input KeyLines
template <class FType>
std::vector<LineSegment<FType>> keyLine2LineSegment(const std::vector<cv::line_descriptor::KeyLine>& klV) {
  std::vector<LineSegment<FType>> lsV;
  lsV.reserve(klV.size());
  for (size_t i = 0; i < klV.size(); ++i) {
    lsV.push_back(keyLine2LineSegment<FType>(klV[i]));
  }
  return lsV;
}

/// @brief Filter stereo matches by keeping only those present in both matches and filter vectors.
/// @tparam FeatureTypeA Match type with queryIdx and trainIdx members
/// @tparam FeatureTypeB Filter type with queryIdx and matchIdx members
/// @param matches Input vector of matches to filter
/// @param filter Vector of filter entries defining valid match pairs
/// @param size1 Number of features in the first (query) set
/// @param size2 Number of features in the second (train) set
/// @return Filtered vector containing only matches that also appear in the filter
template <class FeatureTypeA, class FeatureTypeB>
std::vector<FeatureTypeA> postfilterStereoMatches(std::vector<FeatureTypeA> matches,
                                                  std::vector<FeatureTypeB> filter,
                                                  const int size1,
                                                  const int size2) {
  std::vector<std::vector<int>> map(static_cast<size_t>(size1), std::vector<int>(static_cast<size_t>(size2), 0));
  std::vector<FeatureTypeA> result;

  for (size_t i = 0; i < filter.size(); ++i) {
    map.at(static_cast<size_t>(filter[i].queryIdx)).at(static_cast<size_t>(filter[i].matchIdx)) = 1;
  }
  for (size_t i = 0; i < matches.size(); ++i) {
    if (map.at(static_cast<size_t>(matches[i].queryIdx)).at(static_cast<size_t>(matches[i].trainIdx)) == 1) {
      result.push_back(matches[i]);
    }
  }
  return result;
}

/// @brief Filter matched lines using geometric consistency checks.
/// @tparam FeatureTypeA Match type with queryIdx and trainIdx members
/// @tparam GeoFilter Geometric filter type providing a filter() method
/// @tparam GV Line vector type supporting indexing
/// @param matches Input vector of matches to filter
/// @param filter Geometric filter object applied to each match pair
/// @param l1 Line features from the first (query) image
/// @param l2 Line features from the second (train) image
/// @return Vector of matches that pass the geometric filter
template <class FeatureTypeA, class GeoFilter, class GV>
std::vector<FeatureTypeA> postfilterStereoMatches(std::vector<FeatureTypeA> matches, GeoFilter filter, GV l1, GV l2) {
  std::vector<FeatureTypeA> result;

  for (size_t i = 0; i < matches.size(); ++i) {
    if (!filter.filter(l1[static_cast<size_t>(matches[i].queryIdx)], l2[static_cast<size_t>(matches[i].trainIdx)])) {
      result.push_back(matches[i]);
    }
  }
  return result;
}


/// @brief Filter matched lines using geometric checks, collecting rejected matches.
/// @note Debug variant that also outputs the filtered-out (rejected) matches.
/// @tparam FeatureTypeA Match type with queryIdx and trainIdx members
/// @tparam GeoFilter Geometric filter type providing a filter() method
/// @tparam GV Line vector type supporting indexing
/// @param matches Input vector of matches to filter
/// @param filter Geometric filter object applied to each match pair
/// @param l1 Line features from the first (query) image
/// @param l2 Line features from the second (train) image
/// @param filtered Output vector receiving matches that were rejected by the filter
/// @return Vector of matches that pass the geometric filter
template <class FeatureTypeA, class GeoFilter, class GV>
std::vector<FeatureTypeA> postfilterStereoMatches(
    std::vector<FeatureTypeA> matches, GeoFilter filter, GV l1, GV l2, std::vector<FeatureTypeA>& filtered) {
  std::vector<FeatureTypeA> result;

  for (size_t i = 0; i < matches.size(); ++i) {
    // std::cout << "id: " << i;
    if (!filter.filter(l1[static_cast<size_t>(matches[i].queryIdx)], l2[static_cast<size_t>(matches[i].trainIdx)])) {
      result.push_back(matches[i]);
    } else {
      filtered.push_back(matches[i]);
    }
    // std::cout << std::endl;
  }
  return result;
}

/// @brief Draw matched line segments side by side on a combined output image.
/// @tparam FT Floating-point type for line segment coordinates
/// @tparam DM Descriptor match type (unused in template body, kept for interface compatibility)
/// @tparam GV Line vector type supporting indexing with getStartPoint/getEndPoint
/// @param img1 First (left/query) image
/// @param l1 Line features from the first image
/// @param img2 Second (right/train) image
/// @param l2 Line features from the second image
/// @param matches Vector of DMatch objects defining correspondences
/// @param lineNumber Optional line number labels; if empty, sequential indices are used
/// @param connect If true, draw connecting lines between matched endpoints across images
/// @return Combined image with matched lines drawn in random colors
template <class FT, class DM, class GV>
cv::Mat drawKeyLineMatches(const cv::Mat& img1,
                           const GV& l1,
                           const cv::Mat& img2,
                           const GV& l2,
                           const std::vector<cv::DMatch>& matches,
                           const std::vector<int>& lineNumber = std::vector<int>(),
                           bool connect = false) {
  cv::Size size(img1.cols + img2.cols, MAX(img1.rows, img2.rows));
  cv::Mat outImg, outImgL, outImgR;

  outImg.create(size, CV_MAKETYPE(img1.depth(), 3));
  outImg = cv::Scalar::all(0);
  outImgL = outImg(cv::Rect(0, 0, img1.cols, img1.rows));
  outImgR = outImg(cv::Rect(img1.cols, 0, img2.cols, img2.rows));

  if (img1.type() == CV_8U)
    cv::cvtColor(img1, outImgL, cv::COLOR_GRAY2BGR);
  else
    img1.copyTo(outImgL);

  if (img2.type() == CV_8U)
    cv::cvtColor(img2, outImgR, cv::COLOR_GRAY2BGR);
  else
    img2.copyTo(outImgR);


  cv::RNG& rng = cv::theRNG();

  bool useNumbers = (lineNumber.size() > 0);
  int idx = 0;
  for_each(matches.begin(), matches.end(), [&](const cv::DMatch& m) {
    cv::Vec3i color(20 + rng.uniform(0, 225), 20 + rng.uniform(0, 225), 20 + rng.uniform(0, 225));

    const size_t query = static_cast<size_t>(m.queryIdx), train = static_cast<size_t>(m.trainIdx);
    const std::string label = std::to_string(useNumbers ? lineNumber.at(query) : idx);

    LineSegment<FT, lsfm::Vec2> line1(
        lsfm::Vec4<FT>(lsfm::getX(l1[query].getStartPoint()), lsfm::getY(l1[query].getStartPoint()),
                       lsfm::getX(l1[query].getEndPoint()), lsfm::getY(l1[query].getEndPoint())));
    LineSegment<FT, lsfm::Vec2> line2(
        lsfm::Vec4<FT>(lsfm::getX(l2[train].getStartPoint()), lsfm::getY(l2[train].getStartPoint()),
                       lsfm::getX(l2[train].getEndPoint()), lsfm::getY(l2[train].getEndPoint())));

    lsfm::drawMatch(outImg, outImgL, outImgR, line1, line2, cv::Scalar(color[0], color[1], color[2]), label, connect);
    idx++;
  });

  return outImg;
}


//    void lineMatchingCV(cv::Mat cam0img, cv::Mat cam1img){


//        /* create an LSD detector */
//        Ptr<LSDDetector> lsd = LSDDetector::createLSDDetector();

//        /* create binary masks */
//        cv::Mat mask1 = Mat::ones( cam0img.size(), CV_8UC1 );
//        cv::Mat mask2 = Mat::ones( cam1img.size(), CV_8UC1 );

//        /* create a pointer to a BinaryDescriptor object with default parameters */
//        Ptr<BinaryDescriptor> bd = BinaryDescriptor::createBinaryDescriptor(  );

//        /* detect lines */
//        std::vector<KeyLine> klsd1, klsd2;
//        Mat lsd_descr1, lsd_descr2;
//        lsd->detect( cam0img, klsd1, 2, 2, mask1 );
//        lsd->detect( cam1img, klsd2, 2, 2, mask2 );

//        /* compute descriptors for lines from first octave */
//        bd->compute( cam0img, klsd1, lsd_descr1 );
//        bd->compute( cam1img, klsd2, lsd_descr2 );

//        /* select lines and descriptors from first octave */
//        std::vector<KeyLine> octave0_1, octave0_2;
//        Mat leftDEscr, rightDescr;
//        for ( int i = 0; i < static_cast<int> klsd1.size(); i++ )
//        {
//            if( klsd1[i].octave == 0 )
//            {
//                octave0_1.push_back( klsd1[i] );
//                leftDEscr.push_back( lsd_descr1.row( i ) );
//            }
//        }

//        for ( int j = 0; j < static_cast<int> klsd2.size(); j++ )
//        {
//            if( klsd2[j].octave == 0 )
//            {
//                octave0_2.push_back( klsd2[j] );
//                rightDescr.push_back( lsd_descr2.row( j ) );
//            }
//        }

//        /* create a BinaryDescriptorMatcher object */
//        Ptr<BinaryDescriptorMatcher> bdm = BinaryDescriptorMatcher::createBinaryDescriptorMatcher();

//        /* compute matches */
//        std::vector<DMatch> lsd_matches;
//        bdm->match( leftDEscr, rightDescr, lsd_matches );

//        /* select best matches */
//        std::vector<DMatch> good_matches;
//        good_matches.clear();
//        for ( int i = 0; i < static_cast<int> lsd_matches.size(); i++ )
//        {
//            if( lsd_matches[i].distance < MATCHES_DIST_THRESHOLD_LM )
//                good_matches.push_back( lsd_matches[i] );
//        }


//        /* draw lines extracted from octave 0 */
//        cv::Mat output = cam0img.clone();
//        if( output.channels() == 1 )
//              cvtColor( output, output, COLOR_GRAY2BGR );
//        for ( size_t i = 0; i < octave0_1.size(); i++ )
//        {
//              KeyLine kl = octave0_1[i];
//              {
//                /* get a random color */
//                int R = ( rand() % static_cast<int> ( 255 + 1 ) );
//                int G = ( rand() % static_cast<int> ( 255 + 1 ) );
//                int B = ( rand() % static_cast<int> ( 255 + 1 ) );

//                /* get extremes of line */
//                Point pt1 = Point( kl.startPointX, kl.startPointY );
//                Point pt2 = Point( kl.endPointX, kl.endPointY );

//                /* draw line */
//                line( output, pt1, pt2, Scalar( B, G, R ), 2 );
//              }

//        }


//        imshow("Detected matches", drawKeyLineMatches<FT,DescriptorMatch<FT>>(cam0img, octave0_1, cam1img, octave0_2,
//        good_matches));


//        /* plot matches */
// /*        cv::Mat lsd_outImg;
// //        resize( cam0img, cam0img, Size( cam0img.cols / 2, cam0img.rows / 2 ) );
// //        resize( cam1img, cam1img, Size( cam1img.cols / 2, cam1img.rows / 2 ) );
//        std::vector<char> lsd_mask( lsd_matches.size(), 1 );
//        drawLineMatches( cam0img, octave0_1, cam1img, octave0_2, good_matches, lsd_outImg, Scalar::all( -1 ),
//        Scalar::all( -1 ), lsd_mask,
//                         DrawLinesMatchesFlags::DEFAULT );

//        imshow( "LSD matches", lsd_outImg );
//*/
//        /* show lines on image */
//        imshow( "Lines", output );

//    }

/// @brief Match line descriptors using OpenCV's BinaryDescriptorMatcher.
/// Matches are filtered by MATCHES_DIST_THRESHOLD_LM distance threshold.
/// @param lsd_descr0 Descriptor matrix for the first (query) set of lines
/// @param lsd_descr1 Descriptor matrix for the second (train) set of lines
/// @param mask Which pairs may match (CV_8UC1): a row for each query, a column for each train descriptor, 0 excludes
///             the pair. All pairs may match if it is empty.
/// @return Vector of good DMatch objects passing the distance threshold
inline std::vector<cv::DMatch> lineMatchingLsdAndCV(const cv::Mat& lsd_descr0,
                                                    const cv::Mat& lsd_descr1,
                                                    const cv::Mat& mask = cv::Mat()) {
  /* compute matches */
  std::vector<cv::DMatch> lsd_matches;
  if (mask.empty()) {
    const auto bdm = cv::line_descriptor::BinaryDescriptorMatcher::createBinaryDescriptorMatcher();
    bdm->match(lsd_descr0, lsd_descr1, lsd_matches);
  } else {
    // BinaryDescriptorMatcher only knows a mask of whole query lines, not of pairs
    CV_Assert(mask.type() == CV_8UC1 && mask.rows == lsd_descr0.rows && mask.cols == lsd_descr1.rows);
    cv::BFMatcher(cv::NORM_HAMMING).match(lsd_descr0, lsd_descr1, lsd_matches, mask);
  }

  /* select best matches */
  std::vector<cv::DMatch> good_matches;
  good_matches.clear();
  for (size_t i = 0; i < lsd_matches.size(); i++) {
    if (lsd_matches[i].distance < MATCHES_DIST_THRESHOLD_LM) good_matches.push_back(lsd_matches[i]);
  }
  //        imshow("Detected matches", drawKeyLineMatches<FT,DescriptorMatch<FT>>(cam0gray, klV0, cam1gray, klV1,
  //        good_matches));
  return good_matches;
}

/// @brief Detect, describe, and match line segments between two images.
/// Converts line segments to KeyLines, computes LBD descriptors, then matches them.
/// @tparam LSV Line segment vector type convertible via lineSegment2KeyLine
/// @param cam0gray Grayscale image for the first (query) view
/// @param cam1gray Grayscale image for the second (train) view
/// @param lines0 Line segments detected in the first image
/// @param lines1 Line segments detected in the second image
/// @param mask Which pairs may match (CV_8UC1): a row for each line of lines0, a column for each line of lines1, 0
///             excludes the pair. All pairs may match if it is empty.
/// @return Vector of good DMatch objects passing the distance threshold
template <class LSV>
inline std::vector<cv::DMatch> lineMatchingLsdAndCV(const cv::Mat& cam0gray,
                                                    const cv::Mat& cam1gray,
                                                    const LSV& lines0,
                                                    const LSV& lines1,
                                                    const cv::Mat& mask = cv::Mat()) {
  std::vector<cv::line_descriptor::KeyLine> klV0, klV1;
  klV0 = lineSegment2KeyLine(lines0, cam0gray);
  klV1 = lineSegment2KeyLine(lines1, cam1gray);

  /* create a pointer to a BinaryDescriptor object with default parameters */
  cv::Ptr<cv::line_descriptor::BinaryDescriptor> bd = cv::line_descriptor::BinaryDescriptor::createBinaryDescriptor();

  /* compute descriptors for lines from first octave */
  cv::Mat lsd_descr0, lsd_descr1;
  bd->compute(cam0gray, klV0, lsd_descr0);
  bd->compute(cam1gray, klV1, lsd_descr1);

  return lineMatchingLsdAndCV(lsd_descr0, lsd_descr1, mask);
}

/// @brief Perform left-right consistency check on two sets of matches.
/// Keeps only matches from mVec1 whose inverse (swapped queryIdx/trainIdx) exists in mVec2.
/// @tparam MATCH Match type with queryIdx and trainIdx members
/// @param mVec1 Forward matches (query -> train)
/// @param mVec2 Reverse matches (train -> query)
/// @return Vector of matches from mVec1 that are confirmed by a corresponding reverse match
template <class MATCH>
inline std::vector<MATCH> leftRightCheck(std::vector<MATCH> mVec1, std::vector<MATCH> mVec2) {
  std::vector<MATCH> lrMatches;

  for (size_t i = 0; i < mVec1.size(); ++i) {
    if (std::find_if(mVec2.begin(), mVec2.end(), [&](const cv::DMatch& arg) {
          return arg.trainIdx == mVec1[i].queryIdx && arg.queryIdx == mVec1[i].trainIdx;
        }) != mVec2.end()) {
      lrMatches.push_back(mVec1[i]);
    }
  }
  return lrMatches;
}

/// @brief Compute LBD (Line Band Descriptor) descriptors for a set of KeyLines.
/// @param cam0gray Grayscale image containing the lines
/// @param klV Vector of KeyLine objects to compute descriptors for
/// @param bd BinaryDescriptor instance to use (default: newly created)
/// @return Descriptor matrix where each row is the LBD descriptor for the corresponding KeyLine
inline cv::Mat createLBD(const cv::Mat& cam0gray,
                         std::vector<cv::line_descriptor::KeyLine> klV,
                         const cv::Ptr<cv::line_descriptor::BinaryDescriptor>& bd =
                             cv::line_descriptor::BinaryDescriptor::createBinaryDescriptor()) {
  cv::Mat lsd_descr;
  bd->compute(cam0gray, klV, lsd_descr);
  return lsd_descr;
}
/// @brief Compute LBD descriptors for a set of LineSegment objects.
/// Converts line segments to KeyLines internally before computing descriptors.
/// @tparam FT Floating-point type for line segment coordinates
/// @param cam0gray Grayscale image containing the lines
/// @param lineVec Vector of LineSegment objects to compute descriptors for
/// @param bd BinaryDescriptor instance to use (default: newly created)
/// @return Descriptor matrix where each row is the LBD descriptor for the corresponding line segment
template <class FT>
inline cv::Mat createLBD(const cv::Mat& cam0gray,
                         const std::vector<LineSegment<FT>>& lineVec,
                         const cv::Ptr<cv::line_descriptor::BinaryDescriptor>& bd =
                             cv::line_descriptor::BinaryDescriptor::createBinaryDescriptor()) {
  std::vector<cv::line_descriptor::KeyLine> klV = lineSegment2KeyLine(lineVec, cam0gray);
  return createLBD(cam0gray, klV, bd);
}

/// @brief Match line descriptors with left-right consistency check.
/// Performs bidirectional matching and keeps only mutually consistent matches.
/// @param l_descr0 Descriptor matrix for the first (query) set of lines
/// @param l_descr1 Descriptor matrix for the second (train) set of lines
/// @return Vector of DMatch objects that pass both matching and left-right consistency
inline std::vector<cv::DMatch> matchingLRcheck(const cv::Mat& l_descr0, const cv::Mat& l_descr1) {
  std::vector<cv::DMatch> matches01 = lineMatchingLsdAndCV(l_descr0, l_descr1);
  std::vector<cv::DMatch> matches10 = lineMatchingLsdAndCV(l_descr1, l_descr0);
  return leftRightCheck(matches01, matches10);
}

/// @brief Match line segments between two images with left-right consistency check.
/// Computes LBD descriptors from line segments, then performs bidirectional matching.
/// @tparam LSV Line segment vector type convertible via createLBD
/// @param cam0gray Grayscale image for the first (query) view
/// @param cam1gray Grayscale image for the second (train) view
/// @param lines0 Line segments detected in the first image
/// @param lines1 Line segments detected in the second image
/// @return Vector of DMatch objects that pass both matching and left-right consistency
template <class LSV>
inline std::vector<cv::DMatch> matchingLRcheck(const cv::Mat& cam0gray,
                                               const cv::Mat& cam1gray,
                                               const LSV& lines0,
                                               const LSV& lines1) {
  cv::Mat l_descr0, l_descr1;

  /* create a pointer to a BinaryDescriptor object with default parameters */
  cv::Ptr<cv::line_descriptor::BinaryDescriptor> bd = cv::line_descriptor::BinaryDescriptor::createBinaryDescriptor();

  l_descr0 = createLBD(cam0gray, lines0, bd);
  l_descr1 = createLBD(cam1gray, lines1, bd);
  return matchingLRcheck(l_descr0, l_descr1);
}

}  // namespace lsfm
