//*****************************************************************************************
/// \copyright (c) 2016-2026 Manuel Lange & Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
// The band sums and the descriptor in FdcLBD are adapted from LineDescriptor.cpp of Lilian Zhang's
// LBD code, in the version ported to OpenCV by Manuele Tamburrano and Stefano Fabri
// (https://github.com/mtamburrano/LBD_Descriptor), which is distributed under this license:
//
// Copyright (C) 2011-2012, Lilian Zhang, all rights reserved.
// Copyright (C) 2013, Manuele Tamburrano, Stefano Fabri, all rights reserved.
// Third party copyrights are property of their respective owners.
//
// Redistribution and use in source and binary forms, with or without modification,
// are permitted provided that the following conditions are met:
//
//   * Redistributions of source code must retain the above copyright notice,
//     this list of conditions and the following disclaimer.
//
//   * Redistributions in binary form must reproduce the above copyright notice,
//     this list of conditions and the following disclaimer in the documentation
//     and/or other materials provided with the distribution.
//
//   * The name of the copyright holders may not be used to endorse or promote products
//     derived from this software without specific prior written permission.
//
// This software is provided by the copyright holders and contributors "as is" and
// any express or implied warranties, including, but not limited to, the implied
// warranties of merchantability and fitness for a particular purpose are disclaimed.
// In no event shall the Intel Corporation or contributors be liable for any direct,
// indirect, incidental, special, exemplary, or consequential damages
// (including, but not limited to, procurement of substitute goods or services;
// loss of use, data, or profits; or business interruption) however caused
// and on any theory of liability, whether in contract, strict liability,
// or tort (including negligence or otherwise) arising in any way out of
// the use of this software, even if advised of the possibility of such damage.
//*****************************************************************************************
/// @file FeatureDescriptorLBD.hpp
/// @brief LBD (Line Band Descriptor) feature descriptor implementation.
/// Provides LBD descriptor structure and creator class adapted from Lilian Zhang's work.

#pragma once

#include <geometry/line.hpp>
#include <imgproc/interpolate.hpp>
#include <lfd/FeatureDescriptor.hpp>
#include <opencv2/imgproc/imgproc.hpp>

#include <vector>


namespace lsfm {

/// @brief LBD (Line Band Descriptor) structure.
/// Stores descriptor data as a cv::Mat with L2 distance computation.
/// @tparam FT Float type for descriptor elements
template <class FT>
struct FdLBD {
  /// @brief Construct with an empty descriptor.
  FdLBD() : data() {}
  /// @brief Construct from descriptor matrix.
  /// @param d The descriptor matrix
  FdLBD(const cv::Mat& d) : data(d) {}

  cv::Mat data;  ///< @brief Descriptor data matrix

  /// @brief Compute L2 distance to another descriptor.
  /// @param rhs The other descriptor
  /// @return L2 norm distance
  inline FT distance(const FdLBD<FT>& rhs) const { return static_cast<FT>(cv::norm(data, rhs.data, cv::NORM_L2)); }

  /// @brief Compute L2 distance between two descriptors (static version).
  /// @param lhs First descriptor
  /// @param rhs Second descriptor
  /// @return L2 norm distance
  static inline FT distance(const FdLBD<FT>& lhs, const FdLBD<FT>& rhs) {
    return static_cast<FT>(cv::norm(lhs.data, rhs.data, cv::NORM_L2));
  }

  /// @brief Get descriptor type name.
  /// @return String "LBD"
  std::string name() const { return "LBD"; }
};


/// @brief Feature descriptor creator for the LBD (Line Band Descriptor).
/// Computes LBD descriptors for line segments by projecting image gradients
/// onto a line support region divided into bands, applying Gaussian weighting,
/// and constructing a normalized descriptor vector. Adapted from Lilian Zhang's work.
/// @tparam FT Float type for computations
/// @tparam GT Geometric type representing line segments
/// @tparam MT Matrix element type for gradient images
/// @tparam Interpolator Interpolation strategy for sub-pixel gradient access
template <class FT, class GT = LineSegment<FT>, class MT = short, class Interpolator = RoundNearestInterpolator<FT, MT>>
class FdcLBD : public Fdc<FT, GT, FdLBD<FT>> {
  cv::Mat dx, dy;          ///< @brief Gradient images in x and y direction
  int numBand, widthBand;  ///< @brief Number of bands and width of each band

  std::vector<FT> coefLocal, coefGlobal;  ///< @brief Local and global Gaussian smoothing coefficients
  cv::Mat_<FT> bands;                     ///< @brief Band accumulation matrix (8 rows x numBand cols)
  FT *pgdLBandSum, *ngdLBandSum, *pgdL2BandSum, *ngdL2BandSum, *pgdOBandSum, *ngdOBandSum, *pgdO2BandSum,
      *ngdO2BandSum;  ///< @brief Non-owning pointers into band rows for positive/negative gradient sums

  int heightOfLSP, imageWidth, imageHeight,
      descriptorSize;  ///< @brief Line support region height, image dimensions, and descriptor size

  FT invN2, invN3;  ///< @brief Inverse normalization factors for boundary and interior bands

  /// @brief Maximum element value before re-normalization (empirical, Z. Wang).
  static constexpr FT CLIP_THRESHOLD = FT(0.4);

  // Prevent copying — raw pointers alias into `bands`, so copies would dangle.
  FdcLBD(const FdcLBD&) = delete;
  FdcLBD& operator=(const FdcLBD&) = delete;

  /// @brief Initialize internal coefficients and data structures.
  /// Computes local/global Gaussian smoothing coefficients, sets up band
  /// accumulation matrix, and caches image dimensions and normalization factors.
  void init() {
    // compute local and global band smoothing coefficients
    int isize = widthBand * 3;
    coefLocal.resize(static_cast<size_t>(isize));
    FT u = static_cast<FT>(isize) / static_cast<FT>(2);
    FT sigma = static_cast<FT>(widthBand * 2 + 1) / static_cast<FT>(2);
    FT invsigma2 = static_cast<FT>(-1) / (static_cast<FT>(2) * sigma * sigma);
    FT dis;

    for (int i = 0; i != isize; ++i) {
      dis = static_cast<FT>(i) - u;
      coefLocal[static_cast<size_t>(i)] = static_cast<FT>(exp(static_cast<double>(dis * dis * invsigma2)));
    }

    isize = numBand * widthBand;
    coefGlobal.resize(static_cast<size_t>(isize));
    u = static_cast<FT>(isize) / static_cast<FT>(2);
    sigma = u;
    invsigma2 = static_cast<FT>(-1) / (static_cast<FT>(2) * sigma * sigma);
    for (int i = 0; i != isize; ++i) {
      dis = static_cast<FT>(i) - u;
      coefGlobal[static_cast<size_t>(i)] = static_cast<FT>(exp(static_cast<double>(dis * dis * invsigma2)));
    }


    // the summation of {g_dL |g_dL>0 } etc. for each band of the region;
    bands.create(8, numBand);
    pgdLBandSum = bands.template ptr<FT>();
    ngdLBandSum = pgdLBandSum + numBand;
    pgdL2BandSum = ngdLBandSum + numBand;
    ngdL2BandSum = pgdL2BandSum + numBand;
    pgdOBandSum = ngdL2BandSum + numBand;
    ngdOBandSum = pgdOBandSum + numBand;
    pgdO2BandSum = ngdOBandSum + numBand;
    ngdO2BandSum = pgdO2BandSum + numBand;

    // line support region data
    heightOfLSP = widthBand * numBand;

    imageWidth = dx.cols - 1;
    imageHeight = dx.rows - 1;
    descriptorSize =
        numBand * 8;  // each band, we compute the m( pgdL, ngdL,  pgdO, ngdO) and std( pgdL, ngdL,  pgdO, ngdO);

    invN2 = 1 / static_cast<FT>(widthBand * 2);
    invN3 = 1 / static_cast<FT>(widthBand * 3);
  }

 protected:
  /// @brief Compute LBD descriptor for a single line segment into a raw buffer.
  /// Projects image gradients onto the line support region, accumulates
  /// band statistics with Gaussian weighting, and normalizes the result.
  /// @param line The line segment to compute the descriptor for
  /// @param dst Pointer to output buffer (must hold at least descriptorSize elements)
  void create(const GT& line, FT* dst) override {
    // the summation of {g_dL |g_dL>0 } etc. for each row of the region;
    FT pgdLRowSum, ngdLRowSum, pgdL2RowSum, ngdL2RowSum, pgdORowSum, ngdORowSum, pgdO2RowSum, ngdO2RowSum;

    // store the gradient projection of pixels in support region along dL and dO vector
    FT gDL, gDO, coefInGaussion;
    ;

    int bandID;

    int lengthOfLSP = static_cast<int>(line.length());
    // get current line direction
    Vec<FT, 2> dL = line.direction();

    // exact coordinates
    Vec2<FT> sCor0, sCor, d;
    // convert upper left pos in LSR coords to local coords (rotate + translate)
    sCor0 = line.line2world(Vec2<FT>(-static_cast<FT>(lengthOfLSP - 1) / 2, -static_cast<FT>(heightOfLSP - 1) / 2),
                            line.centerPoint());

    bands.setTo(0);

    for (int hID = 0; hID < heightOfLSP; ++hID) {
      sCor = sCor0;

      pgdLRowSum = 0;
      ngdLRowSum = 0;
      pgdORowSum = 0;
      ngdORowSum = 0;

      for (int wID = 0; wID < lengthOfLSP; ++wID) {
        // To achieve rotation invariance, each simple gradient is rotated aligned with
        // the line direction and clockwise orthogonal direction.
        d.x() = Interpolator::get(dx, sCor);
        d.y() = Interpolator::get(dy, sCor);

        gDL = line.project(d);        // dx * dL[0] + dy * dL[1];
        gDO = line.normalProject(d);  // dx * dO[0] + dy * dO[1];

        if (gDL > 0)
          pgdLRowSum += gDL;
        else
          ngdLRowSum -= gDL;

        if (gDO > 0)
          pgdORowSum += gDO;
        else
          ngdORowSum -= gDO;

        // next pixel in line dir
        sCor.x() += dL[0];
        sCor.y() += dL[1];
      }
      // next row
      sCor0.x() -= dL[1];
      sCor0.y() += dL[0];

      // compute band
      coefInGaussion = coefGlobal[static_cast<size_t>(hID)];
      pgdLRowSum = coefInGaussion * pgdLRowSum;
      ngdLRowSum = coefInGaussion * ngdLRowSum;
      pgdL2RowSum = pgdLRowSum * pgdLRowSum;
      ngdL2RowSum = ngdLRowSum * ngdLRowSum;
      pgdORowSum = coefInGaussion * pgdORowSum;
      ngdORowSum = coefInGaussion * ngdORowSum;
      pgdO2RowSum = pgdORowSum * pgdORowSum;
      ngdO2RowSum = ngdORowSum * ngdORowSum;

      // compute {g_dL |g_dL>0 }, {g_dL |g_dL<0 },
      //{g_dO |g_dO>0 }, {g_dO |g_dO<0 } of each band in the line support region
      // first, current row belong to current band;
      bandID = hID / widthBand;
      coefInGaussion = coefLocal[static_cast<size_t>(hID % widthBand) + static_cast<size_t>(widthBand)];
      pgdLBandSum[bandID] += coefInGaussion * pgdLRowSum;
      ngdLBandSum[bandID] += coefInGaussion * ngdLRowSum;
      pgdL2BandSum[bandID] += coefInGaussion * coefInGaussion * pgdL2RowSum;
      ngdL2BandSum[bandID] += coefInGaussion * coefInGaussion * ngdL2RowSum;
      pgdOBandSum[bandID] += coefInGaussion * pgdORowSum;
      ngdOBandSum[bandID] += coefInGaussion * ngdORowSum;
      pgdO2BandSum[bandID] += coefInGaussion * coefInGaussion * pgdO2RowSum;
      ngdO2BandSum[bandID] += coefInGaussion * coefInGaussion * ngdO2RowSum;

      // In order to reduce boundary effect along the line gradient direction,
      // a row's gradient will contribute not only to its current band, but also
      // to its nearest upper and down band with gaussCoefL_.
      bandID--;
      // the band above the current band
      if (bandID >= 0) {
        coefInGaussion = coefLocal[static_cast<size_t>(hID % widthBand) + 2 * static_cast<size_t>(widthBand)];
        pgdLBandSum[bandID] += coefInGaussion * pgdLRowSum;
        ngdLBandSum[bandID] += coefInGaussion * ngdLRowSum;
        pgdL2BandSum[bandID] += coefInGaussion * coefInGaussion * pgdL2RowSum;
        ngdL2BandSum[bandID] += coefInGaussion * coefInGaussion * ngdL2RowSum;
        pgdOBandSum[bandID] += coefInGaussion * pgdORowSum;
        ngdOBandSum[bandID] += coefInGaussion * ngdORowSum;
        pgdO2BandSum[bandID] += coefInGaussion * coefInGaussion * pgdO2RowSum;
        ngdO2BandSum[bandID] += coefInGaussion * coefInGaussion * ngdO2RowSum;
      }

      bandID = bandID + 2;
      // the band below the current band
      if (bandID < numBand) {
        coefInGaussion = coefLocal[static_cast<size_t>(hID % widthBand)];
        pgdLBandSum[bandID] += coefInGaussion * pgdLRowSum;
        ngdLBandSum[bandID] += coefInGaussion * ngdLRowSum;
        pgdL2BandSum[bandID] += coefInGaussion * coefInGaussion * pgdL2RowSum;
        ngdL2BandSum[bandID] += coefInGaussion * coefInGaussion * ngdL2RowSum;
        pgdOBandSum[bandID] += coefInGaussion * pgdORowSum;
        ngdOBandSum[bandID] += coefInGaussion * ngdORowSum;
        pgdO2BandSum[bandID] += coefInGaussion * coefInGaussion * pgdO2RowSum;
        ngdO2BandSum[bandID] += coefInGaussion * coefInGaussion * ngdO2RowSum;
      }
    }

    // construct line descriptor
    FT* desVec = dst;
    int desID;
    // Note that the first and last bands only have (lengthOfLSP * widthBand * 2.0) pixels which are counted.
    FT invN, temp;
    for (bandID = 0; bandID < numBand; ++bandID) {
      if (bandID == 0 || bandID == numBand - 1)
        invN = invN2;
      else
        invN = invN3;

      desID = bandID * 8;
      temp = pgdLBandSum[bandID] * invN;
      desVec[desID] = temp;  // mean value of pgdL;
      desVec[desID + 4] =
          static_cast<FT>(sqrt(std::max(FT(0), pgdL2BandSum[bandID] * invN - temp * temp)));  // std value of pgdL;

      temp = ngdLBandSum[bandID] * invN;
      desVec[desID + 1] = temp;  // mean value of ngdL;
      desVec[desID + 5] =
          static_cast<FT>(sqrt(std::max(FT(0), ngdL2BandSum[bandID] * invN - temp * temp)));  // std value of ngdL;

      temp = pgdOBandSum[bandID] * invN;
      desVec[desID + 2] = temp;  // mean value of pgdO;
      desVec[desID + 6] =
          static_cast<FT>(sqrt(std::max(FT(0), pgdO2BandSum[bandID] * invN - temp * temp)));  // std value of pgdO;

      temp = ngdOBandSum[bandID] * invN;
      desVec[desID + 3] = temp;  // mean value of ngdO;
      desVec[desID + 7] =
          static_cast<FT>(sqrt(std::max(FT(0), ngdO2BandSum[bandID] * invN - temp * temp)));  // std value of ngdO;
    }

    // Normalize means and standard deviations separately.
    // Accumulate sum-of-squares for means (indices 0-3 per band)
    // and stds (indices 4-7 per band) across ALL bands.
    FT sumSqM = 0;
    FT sumSqS = 0;
    for (int i = 0; i < numBand; ++i) {
      int base = i * 8;
      for (int k = 0; k < 4; ++k) sumSqM += dst[base + k] * dst[base + k];
      for (int k = 4; k < 8; ++k) sumSqS += dst[base + k] * dst[base + k];
    }
    FT invNormM = (sumSqM > 0) ? static_cast<FT>(1) / static_cast<FT>(sqrt(sumSqM)) : 0;
    FT invNormS = (sumSqS > 0) ? static_cast<FT>(1) / static_cast<FT>(sqrt(sumSqS)) : 0;
    for (int i = 0; i < numBand; ++i) {
      int base = i * 8;
      for (int k = 0; k < 4; ++k) dst[base + k] *= invNormM;
      for (int k = 4; k < 8; ++k) dst[base + k] *= invNormS;
    }

    cv::Mat dstMat(1, descriptorSize, cv::DataType<FT>::type, dst);
    // In order to reduce the influence of non-linear illumination,
    // a threshold is used to limit the value of element in the unit feature
    // vector no larger than this threshold. In Z.Wang's work, a value of 0.4 is found
    // empirically to be a proper threshold.
    dstMat.setTo(CLIP_THRESHOLD, dstMat > CLIP_THRESHOLD);

    // re-normalize desVec; a segment shorter than a pixel or a region without gradient leaves it all zeros
    const double norm = cv::norm(dstMat, cv::NORM_L2);
    if (norm > 0) dstMat *= 1.0 / static_cast<FT>(norm);
  }

 public:
  /// @brief Shared pointer to base descriptor creator
  typedef typename Fdc<FT, GT, FdLBD<FT>>::Ptr FdcPtr;
  /// @brief Shared pointer to object-based descriptor creator
  typedef typename FdcObj<FT, GT, FdLBD<FT>>::Ptr CustomFdcPtr;
  /// @brief Shared pointer to matrix-based descriptor creator
  typedef typename FdcMat<FT, GT>::Ptr SimpleFdcPtr;
  /// @brief The descriptor type produced by this creator
  typedef FdLBD<FT> descriptor_type;

  /// @brief Construct from gradient images.
  /// @param dxImg Gradient image in x direction
  /// @param dyImg Gradient image in y direction
  /// @param nBand Number of bands in the line support region (default 9)
  /// @param wBand Width of each band in pixels (default 7)
  FdcLBD(const cv::Mat& dxImg, const cv::Mat& dyImg, ushort nBand = 9, ushort wBand = 7)
      : dx(dxImg),
        dy(dyImg),
        numBand(nBand),
        widthBand(wBand),
        coefLocal(),
        coefGlobal(),
        bands(),
        pgdLBandSum(nullptr),
        ngdLBandSum(nullptr),
        pgdL2BandSum(nullptr),
        ngdL2BandSum(nullptr),
        pgdOBandSum(nullptr),
        ngdOBandSum(nullptr),
        pgdO2BandSum(nullptr),
        ngdO2BandSum(nullptr),
        heightOfLSP(0),
        imageWidth(0),
        imageHeight(0),
        descriptorSize(0),
        invN2(0),
        invN3(0) {
    this->options_.push_back(OptionManager::OptionEntry("num_band", nBand, "ushort", "Number of bands."));
    this->options_.push_back(OptionManager::OptionEntry("width_band", wBand, "ushort", "Width of band."));

    init();
  }

  /// @brief Construct from a named matrix map.
  /// Looks for "dx"/"gx" and "dy"/"gy" keys in the map.
  /// @param data Map of named matrices containing gradient data
  /// @param nBand Number of bands in the line support region (default 9)
  /// @param wBand Width of each band in pixels (default 7)
  FdcLBD(const MatMap& data, ushort nBand = 9, ushort wBand = 7)
      : numBand(nBand),
        widthBand(wBand),
        coefLocal(),
        coefGlobal(),
        bands(),
        pgdLBandSum(nullptr),
        ngdLBandSum(nullptr),
        pgdL2BandSum(nullptr),
        ngdL2BandSum(nullptr),
        pgdOBandSum(nullptr),
        ngdOBandSum(nullptr),
        pgdO2BandSum(nullptr),
        ngdO2BandSum(nullptr),
        heightOfLSP(0),
        imageWidth(0),
        imageHeight(0),
        descriptorSize(0),
        invN2(0),
        invN3(0) {
    this->options_.push_back(OptionManager::OptionEntry("num_band", nBand, "ushort", "Number of bands."));
    this->options_.push_back(OptionManager::OptionEntry("width_band", wBand, "ushort", "Width of band."));

    FdcLBD::setData(data);
  }

  /// @brief Factory method to create a shared FdcLBD from gradient images.
  /// @param dxImg Gradient image in x direction
  /// @param dyImg Gradient image in y direction
  /// @param nBand Number of bands (default 9)
  /// @param wBand Width of each band (default 7)
  /// @return Shared pointer to the created FdcLBD instance
  static FdcPtr createFdc(const cv::Mat& dxImg, const cv::Mat& dyImg, ushort nBand = 9, ushort wBand = 7) {
    return FdcPtr(new FdcLBD<FT, GT, MT, Interpolator>(dxImg, dyImg, nBand, wBand));
  }

  /// @brief Factory method to create a shared FdcLBD from a named matrix map.
  /// @param data Map of named matrices containing gradient data
  /// @param nBand Number of bands (default 9)
  /// @param wBand Width of each band (default 7)
  /// @return Shared pointer to the created FdcLBD instance
  static FdcPtr createFdc(const MatMap& data, ushort nBand = 9, ushort wBand = 7) {
    return FdcPtr(new FdcLBD<FT, GT, MT, Interpolator>(data, nBand, wBand));
  }

  using FdcMatI<FT, GT>::create;
  using FdcObjI<FT, GT, FdLBD<FT>>::create;

  /// @brief Create a single LBD descriptor from a geometric object.
  /// @param input The geometric object (line segment) to describe
  /// @param dst Output descriptor object
  void create(const GT& input, FdLBD<FT>& dst) override {
    if (dst.data.empty() || dst.data.cols != descriptorSize) dst.data.create(1, descriptorSize, cv::DataType<FT>::type);
    this->create(input, dst.data.template ptr<FT>());
  }

  /// @brief Create a single LBD descriptor as a cv::Mat from a geometric object.
  /// @param input The geometric object (line segment) to describe
  /// @param dst Output matrix (1 x descriptorSize)
  void create(const GT& input, cv::Mat& dst) override {
    if (dst.empty() || dst.cols != descriptorSize) dst.create(1, descriptorSize, cv::DataType<FT>::type);
    this->create(input, dst.template ptr<FT>());
  }

  /// @brief Get the size of a single descriptor.
  /// @return Number of elements (columns in cv::Mat) per descriptor
  size_t size() const override { return static_cast<size_t>(descriptorSize); }

  /// @brief Set internal gradient data after construction.
  /// Accepts "dx"/"gx" and "dy"/"gy" keys from the matrix map and re-initializes.
  /// @param data Map of named matrices containing gradient data
  void setData(const MatMap& data) override {
    bool doInit = false;

    MatMap::const_iterator f = data.find("dx");
    if (f != data.end()) {
      dx = f->second;
      doInit = true;
    } else {
      f = data.find("gx");
      if (f != data.end()) {
        dx = f->second;
        doInit = true;
      }
    }

    f = data.find("dy");
    if (f != data.end()) {
      dy = f->second;
      doInit = true;
    } else {
      f = data.find("gy");
      if (f != data.end()) {
        dy = f->second;
        doInit = true;
      }
    }

    if (doInit) init();
  }

 protected:
  /// @brief Apply a runtime option change.
  /// Supports "num_band" (1-100) and "width_band" (1-100).
  /// @param name Option name
  /// @param value New option value
  void setOptionImpl(const std::string& name, double value) override {
    if (name == "num_band") {
      if (value >= 1 && value <= 100) {
        numBand = static_cast<ushort>(value);
        this->options_[0].value = numBand;
        init();
      }
    } else if (name == "width_band") {
      if (value >= 1 && value <= 100) {
        widthBand = static_cast<ushort>(value);
        this->options_[1].value = widthBand;
        init();
      }
    }
  }
};
}  // namespace lsfm
