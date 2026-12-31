//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file results.hpp
/// @brief Visualization and serialization helpers for evaluation results.
/// Provides functions for saving direction maps, edge maps and phase maps to image files.

#pragma once

#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>

#include <cmath>
#include <string>


namespace lsfm {

/// @brief Convert direction value to a color for visualization.
/// Maps a direction angle to a color from a cyclic 8-color palette.
/// @tparam FT Floating-point type
/// @param val Direction value in radians
/// @return BGR color vector
template <class FT>
inline cv::Vec3b dirColor(FT val) {
  static const cv::Vec3b colors[] = {cv::Vec3b(255, 0, 150), cv::Vec3b(255, 0, 255), cv::Vec3b(0, 0, 255),
                                     cv::Vec3b(0, 150, 255), cv::Vec3b(0, 255, 255), cv::Vec3b(0, 255, 0),
                                     cv::Vec3b(255, 255, 0), cv::Vec3b(255, 0, 0)};
  // eight steps make a full turn, and the first color stands for -pi
  auto color = [](int step) { return cv::Vec<FT, 3>(colors[static_cast<size_t>(((step + 4) % 8 + 8) % 8)]); };
  const FT div = val / static_cast<FT>(CV_PI / 4);
  const int divi = static_cast<int>(div);
  const cv::Vec<FT, 3> a = color(divi), b = color(divi + (val < 0 ? -1 : 1));
  return a + (b - a) * (std::abs(div) - static_cast<FT>(std::abs(divi)));
}

/// @brief Convert a matrix to the specified floating-point type.
/// @tparam FT Target floating-point type
/// @param in Input matrix
/// @return Converted matrix (or copy if already correct type)
template <class FT>
inline cv::Mat convertTo(const cv::Mat& in) {
  cv::Mat out;
  if (in.type() != cv::DataType<FT>::type)
    in.convertTo(out, cv::DataType<FT>::type);
  else
    in.copyTo(out);
  return out;
}

/// @brief Apply border to input matrix in-place.
/// @param inout Input/output matrix to add border to
/// @param border Border width in pixels. A positive value enlarges the image by that much on each side, a negative
///        value keeps the size and paints a frame of that width over the outer pixels, 0 changes nothing.
/// @param borderType OpenCV border type (default: BORDER_CONSTANT), used for a positive @p border only
/// @param color Color of a constant border or of the painted frame
/// @return The modified matrix (shares its data with @p inout)
cv::Mat applyBorder(cv::Mat& inout,
                    int border,
                    int borderType = cv::BORDER_CONSTANT,
                    const cv::Scalar& color = cv::Scalar());

/// @brief Apply border to input matrix and return a new matrix.
/// @param in Input matrix (unchanged)
/// @param border Border width in pixels, with the same meaning as for applyBorder()
/// @param borderType OpenCV border type (default: BORDER_CONSTANT), used for a positive @p border only
/// @param color Color of a constant border or of the painted frame
/// @return New matrix with border applied
cv::Mat applyBorderCopy(const cv::Mat& in,
                        int border,
                        int borderType = cv::BORDER_CONSTANT,
                        const cv::Scalar& color = cv::Scalar());

/// @brief Create a color image of a direction coded edge map.
///
/// Pixels with the values 0 to 7 each get their own color, all others are black.
/// @param emap Single channel direction map
/// @return Image of type CV_8UC3 and the size of @p emap
cv::Mat createNMS(const cv::Mat& emap);

/// @brief Save direction map as a color-coded PNG image.
/// @tparam FT Floating-point type of direction data
/// @param data Direction matrix
/// @param name Output filename (without extension)
/// @param mask Optional mask (non-zero pixels are visualized)
/// @param border Border size to add around the image
template <class FT>
void saveDir(const cv::Mat& data, const std::string& name, const cv::Mat& mask = cv::Mat(), int border = 0) {
  cv::Mat tmp(data.size(), CV_8UC3);
  cv::Vec3b* pdst = tmp.ptr<cv::Vec3b>();
  if (data.isContinuous() && data.isContinuous()) {
    const FT* pd = data.ptr<FT>();
    int size = data.rows * data.cols;
    for (int j = 0; j != size; ++j) {
      pdst[j] = dirColor(pd[j]);
    }
  } else {
    for (int i = 0; i != data.rows; ++i, pdst += data.cols) {
      const FT* pd = data.ptr<FT>(i);
      for (int j = 0; j != data.cols; ++j) {
        pdst[j] = dirColor(pd[j]);
      }
    }
  }
  if (!mask.empty()) tmp.setTo(cv::Scalar(0, 0, 0), mask == 0);
  cv::imwrite(name + ".png", applyBorder(tmp, border));
}

/// @brief Save phase map as a color-coded PNG weighted by energy.
/// @tparam FT Floating-point type of phase/energy data
/// @param data Phase matrix
/// @param name Output filename (without extension)
/// @param energy Energy/magnitude matrix for weighting colors
/// @param border Border size to add around the image
template <class FT>
void savePhase(const cv::Mat& data, const std::string& name, const cv::Mat& energy, int border = 0) {
  double vmin, vmax;
  cv::minMaxIdx(energy, &vmin, &vmax);
  cv::Mat en = energy / vmax;

  cv::Mat tmp(data.size(), CV_8UC3);
  cv::Vec3b* pdst = tmp.ptr<cv::Vec3b>();
  if (data.isContinuous() && en.isContinuous()) {
    const FT* pd = data.ptr<FT>();
    const FT* pe = en.ptr<FT>();
    int size = data.rows * data.cols;
    for (int j = 0; j != size; ++j) {
      pdst[j] = dirColor(pd[j]) * pe[j];
    }
  } else {
    for (int i = 0; i != data.rows; ++i, pdst += data.cols) {
      const FT* pd = data.ptr<FT>(i);
      const FT* pe = en.ptr<FT>(i);
      for (int j = 0; j != data.cols; ++j) {
        pdst[j] = dirColor(pd[j]) * pe[j];
      }
    }
  }
  cv::imwrite(name + ".png", applyBorder(tmp, border));
}

/// @brief Save a direction coded edge map as a color PNG image, colored as by createNMS().
/// @param data Single channel direction map
/// @param name Output filename (without extension)
/// @param border Border size to add around the image
void saveEdge(const cv::Mat& data, const std::string& name, int border = 0);

/// @brief Save a matrix as a normalized grayscale PNG image.
/// @param data Input matrix (any depth)
/// @param name Output filename (without extension)
/// @param border Border size to add around the image
void saveNormalized(const cv::Mat& data, const std::string& name, int border = 0);

}  // namespace lsfm
