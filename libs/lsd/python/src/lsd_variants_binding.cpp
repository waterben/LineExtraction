/// @file lsd_variants_binding.cpp
/// @brief pybind11 bindings of the LsdEL variants with other edge sources, in double precision.
///
/// The variant with the SUSAN gradient is not under the MIT license and is not here.

#include "lsd_binding.hpp"
#include <lsd/lsd_el_variants.hpp>
#include <pybind11/pybind11.h>

#include <string>

namespace py = pybind11;

namespace lsfm {
namespace python {

namespace {

/// @brief Bind one variant.
/// @tparam DET Detector type
/// @param m The pybind11 module
/// @param name Python class name
/// @param edges What finds its edges, as a sentence
/// @param channels Number of channels its images have
template <class DET>
void bind_variant(py::module_& m, const char* name, const std::string& edges, int channels = 1) {
  auto cls =
      bind_checked_detector<DET>(m, name,
                                 "LsdEL on " + edges +
                                     ", double precision.\n\n"
                                     "The filter has parameters of its own, named grad_*; values() lists all.\n\n"
                                     "Parameters (via set_value):\n"
                                     "    'nms_th_low': Lower edge threshold\n"
                                     "    'nms_th_high': Upper edge threshold\n"
                                     "    'edge_min_pixels': Min edge segment pixels\n"
                                     "    'split_error_distance': Split distance\n"
                                     "    'split_min_length': Min pixels of a segment after a split\n"
                                     "    'nfa_log_e': NFA acceptance threshold, -log10(epsilon)\n"
                                     "    'line_flags': Flags (EL_USE_NFA, EL_USE_PRECISE_SPE)",
                                 channels);
  def_segment_map(cls);
}

}  // namespace

void bind_lsd_variants(py::module_& m) {
  using Variants = ElVariants<double>;
  const std::string odd = "the extrema of the odd response of ";
  const std::string even = "the zero crossings of the even response of ";

  bind_variant<Variants::QfstOdd>(m, "LsdELQfstOdd_f64", odd + "second order Gaussian quadrature filters");
  bind_variant<Variants::SqOdd>(m, "LsdELSqOdd_f64", odd + "a spherical quadrature filter");
  bind_variant<Variants::SqfOdd>(m, "LsdELSqfOdd_f64", odd + "a difference of Poisson quadrature filter");
  bind_variant<Variants::SqlgfOdd>(m, "LsdELSqlgfOdd_f64", odd + "a log-Gabor quadrature filter");
  bind_variant<Variants::QfstEven>(m, "LsdELQfstEven_f64", even + "second order Gaussian quadrature filters");
  bind_variant<Variants::SqEven>(m, "LsdELSqEven_f64", even + "a spherical quadrature filter");
  bind_variant<Variants::SqfEven>(m, "LsdELSqfEven_f64", even + "a difference of Poisson quadrature filter");
  bind_variant<Variants::SqlgfEven>(m, "LsdELSqlgfEven_f64", even + "a log-Gabor quadrature filter");
  bind_variant<Variants::Pclg>(m, "LsdELPclg_f64", "phase congruency of log-Gabor filters");
  bind_variant<Variants::Pcsq>(m, "LsdELPcsq_f64", "phase congruency of quadrature filters");
  bind_variant<Variants::Pclsq>(m, "LsdELPclsq_f64", "the Laplacian of spherical quadrature phase congruency");
  bind_variant<Variants::Pclsqf>(m, "LsdELPclsqf_f64", "the Laplacian of difference of Poisson phase congruency");
  bind_variant<Variants::Rmg>(m, "LsdELRmg_f64", "the morphological gradient of a gray image");
  bind_variant<Variants::Rcmg>(m, "LsdELRcmg_f64", "the morphological color gradient", 3);
}

}  // namespace python
}  // namespace lsfm
