/// @file module_el_variants.cpp
/// @brief pybind11 module with the analyzer's LsdEL variants, for tuning their presets.
///
/// Links the contrib gradients (SUSAN), so it is for evaluation only and in no wheel.

#include <cvnp/cvnp.h>
#include <lsd/lsd_el_susan.hpp>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace py = pybind11;

namespace {

/// @brief An edge response filter that keeps its response while the image stays the same.
///
/// A search tries hundreds of thresholds on every image, and none of them
/// changes the response, which takes most of the time.
/// @tparam FILTER Edge response filter
template <class FILTER>
class KeptFilter : public FILTER {
  cv::Mat last_{};

 public:
  /// @brief Filter an image, unless it is the one of the last call.
  /// @param img Input image, whose pixels must not change while it is in use
  void process(const cv::Mat& img) {
    if (img.data == last_.data && img.size() == last_.size() && img.type() == last_.type()) return;
    FILTER::process(img);
    last_ = img;
  }
};

using Variants = lsfm::ElSusanVariants<double, lsfm::Vec2, lsfm::Vec2i, KeptFilter>;

template <class DET>
void bind(py::module_& m, const char* name) {
  using Base = lsfm::LsdBase<double, lsfm::Vec2>;
  py::class_<DET, Base>(m, name)
      .def(py::init<>())
      .def("detect", static_cast<void (DET::*)(const cv::Mat&)>(&DET::detect), py::arg("image"), py::keep_alive<1, 2>())
      .def("line_segments", &DET::lineSegments, py::return_value_policy::reference_internal);
}

}  // namespace

PYBIND11_MODULE(el_variants, m) {
  // le_lsd registers LsdBase, the base class of every detector here.
  py::module_::import("le_lsd");

  m.doc() =
      "The LsdEL variants of the line analyzer (double precision).\n\n"
      "A detector filters an image once and keeps the response until it gets\n"
      "another one, so do not write to an image that it has seen.";

  bind<Variants::QfstOdd>(m, "QfstOdd");
  bind<Variants::SqOdd>(m, "SqOdd");
  bind<Variants::SqfOdd>(m, "SqfOdd");
  bind<Variants::SqlgfOdd>(m, "SqlgfOdd");
  bind<Variants::QfstEven>(m, "QfstEven");
  bind<Variants::SqEven>(m, "SqEven");
  bind<Variants::SqfEven>(m, "SqfEven");
  bind<Variants::SqlgfEven>(m, "SqlgfEven");
  bind<Variants::Pclg>(m, "Pclg");
  bind<Variants::Pcsq>(m, "Pcsq");
  bind<Variants::Pclsq>(m, "Pclsq");
  bind<Variants::Pclsqf>(m, "Pclsqf");
  bind<Variants::Susan>(m, "Susan");
  bind<Variants::Rmg>(m, "Rmg");
  bind<Variants::Rcmg>(m, "Rcmg");
}
