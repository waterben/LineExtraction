//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file module_line_descriptors.cpp
/// @brief pybind11 module with the distances of the generic and the left-right descriptors, for measuring them.

#include <cvnp/cvnp.h>
#include <lfd/GenericDescriptor.hpp>
#include <lfd/LRDescriptor.hpp>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <stdexcept>
#include <string>
#include <vector>

namespace py = pybind11;

namespace {

using Segment = lsfm::LineSegment<double>;
using Segments = std::vector<Segment>;

/// @brief Describe the segments of two images and give the distance of every pair.
template <class Creator>
cv::Mat distances_of(
    const lsfm::MatMap& data_a, const Segments& a, const lsfm::MatMap& data_b, const Segments& b, double pos) {
  Creator creator_a(data_a, pos);
  Creator creator_b(data_b, pos);
  std::vector<typename Creator::descriptor_type> described_a(a.size()), described_b(b.size());
  for (std::size_t i = 0; i < a.size(); ++i) creator_a.create(a[i], described_a[i]);
  for (std::size_t j = 0; j < b.size(); ++j) creator_b.create(b[j], described_b[j]);

  cv::Mat ret(static_cast<int>(a.size()), static_cast<int>(b.size()), CV_64F);
  for (int i = 0; i < ret.rows; ++i) {
    for (int j = 0; j < ret.cols; ++j) {
      ret.at<double>(i, j) =
          described_a[static_cast<std::size_t>(i)].distance(described_b[static_cast<std::size_t>(j)]);
    }
  }
  return ret;
}

/// @brief Pick the creator of a kind of descriptor with the helper that reads the image.
template <class Helper>
cv::Mat distances_with(bool left_right,
                       const lsfm::MatMap& data_a,
                       const Segments& a,
                       const lsfm::MatMap& data_b,
                       const Segments& b,
                       double pos) {
  if (left_right) return distances_of<lsfm::FdcGenericLR<double, Segment, Helper>>(data_a, a, data_b, b, pos);
  return distances_of<lsfm::FdcGeneric<double, Segment, Helper>>(data_a, a, data_b, b, pos);
}

cv::Mat distances(bool left_right,
                  const std::string& helper,
                  const std::map<std::string, cv::Mat>& data_a,
                  const Segments& a,
                  const std::map<std::string, cv::Mat>& data_b,
                  const Segments& b,
                  double pos) {
  const lsfm::MatMap map_a(data_a.begin(), data_a.end()), map_b(data_b.begin(), data_b.end());
  if (helper == "img") {
    return distances_with<lsfm::GchImgInterpolate<double>>(left_right, map_a, a, map_b, b, pos);
  }
  if (helper == "grad") {
    return distances_with<lsfm::GchGradInterpolate<double>>(left_right, map_a, a, map_b, b, pos);
  }
  if (helper == "gradimg") {
    return distances_with<lsfm::GchGradImgInterpolate<double>>(left_right, map_a, a, map_b, b, pos);
  }
  throw std::invalid_argument("helper must be 'img', 'grad' or 'gradimg'");
}

}  // namespace

PYBIND11_MODULE(line_descriptors, m) {
  // le_geometry registers the segment type.
  py::module_::import("le_geometry");

  m.doc() = "Distances of the generic and the left-right line descriptors (double precision).";
  m.def("distances", &distances, py::arg("left_right"), py::arg("helper"), py::arg("data_a"), py::arg("lines_a"),
        py::arg("data_b"), py::arg("lines_b"), py::arg("pos") = -1.0,
        "Distance of every segment of the first image to every segment of the second one.\n\n"
        "Args:\n"
        "    left_right: FdcGenericLR in place of FdcGeneric.\n"
        "    helper: What is read: 'img', 'grad' or 'gradimg'.\n"
        "    data_a: 'img' (uint8) and 'gx', 'gy' (int16) of the first image.\n"
        "    lines_a: List of LineSegment_f64 of the first image.\n"
        "    data_b: The same of the second image.\n"
        "    lines_b: Its segments.\n"
        "    pos: Offset of the first band from the line, in pixels.");
}
