//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file lsd_el_variants.hpp
/// @brief LsdEL with other edge sources than the Sobel gradient.
///
/// The analyzer lists these detectors as "LSD EL ...", and
/// evaluation/python/tools/optimize_presets.py tunes their presets. Both take the
/// types from here, so a preset always belongs to the detector it was tuned on.
/// The variant with the SUSAN gradient, which is not under the MIT license, is in
/// lsd/lsd_el_susan.hpp.

#pragma once

#ifndef USE_PERIODIC_FFT
#  define USE_PERIODIC_FFT
#endif

#include <edge/edge_source.hpp>
#include <edge/nms.hpp>
#include <edge/zc.hpp>
#include <imgproc/gradient_adapter.hpp>
#include <imgproc/pc_lgf.hpp>
#include <imgproc/pc_sqf.hpp>
#include <imgproc/quadratureG2.hpp>
#include <imgproc/quadratureLGF.hpp>
#include <imgproc/quadratureS.hpp>
#include <imgproc/quadratureSF.hpp>
#include <imgproc/rcmg.hpp>
#include <lsd/lsd_el.hpp>

namespace lsfm {

/// @brief The edge response filter itself, the default for AS of @ref ElVariants.
/// @tparam FILTER Edge response filter
template <class FILTER>
using PlainFilter = FILTER;

/// @brief The LsdEL detectors with other edge sources than the Sobel gradient.
/// @tparam FT Floating-point type
/// @tparam LPT Line point template
/// @tparam PT Point type for internal calculations
/// @tparam AS Turns each edge response filter into the type to use for it
template <class FT, template <class> class LPT = Vec2, class PT = LPT<int>, template <class> class AS = PlainFilter>
struct ElVariants {
  /// @brief LsdEL with an edge source.
  /// @tparam SOURCE Edge source that finds the edge pixels
  template <class SOURCE>
  using El = LsdEL<FT, LPT, PT, SOURCE>;

  /// @brief Edge pixel extractors.
  /// @{
  using Nms = NonMaximaSuppression<FT, FT, FT>;
  using Nms4 = NonMaximaSuppression<FT, FT, FT, FastNMS4<FT, FT, FT>>;
  using NmsInt4 = NonMaximaSuppression<short, int, FT, FastNMS4<short, int, FT>>;
  using Zc = ZeroCrossing<FT, FT, FT>;
  using Zc4 = ZeroCrossing<FT, FT, FT, FastZC<FT, FT, FT, NCC_BASIC, EZCMap4>>;
  /// @}

  /// @brief Quadrature filters, extrema of the odd response.
  /// @{
  using QfstOdd = El<EdgeSourceQUAD<AS<QuadratureG2<uchar, FT>>, Nms4>>;
  using SqOdd = El<EdgeSourceQUAD<AS<QuadratureS<uchar, FT, FT>>, Nms>>;
  using SqfOdd = El<EdgeSourceQUAD<AS<QuadratureSF<uchar, FT>>, Nms>>;
  using SqlgfOdd = El<EdgeSourceQUAD<AS<QuadratureLGF<uchar, FT>>, Nms>>;
  /// @}

  /// @brief Quadrature filters, zero crossings of the even response.
  /// @{
  using QfstEven = El<EdgeSourceQUADZC<AS<QuadratureG2<uchar, FT>>, Zc4>>;
  using SqEven = El<EdgeSourceQUADZC<AS<QuadratureS<uchar, FT, FT>>, Zc>>;
  using SqfEven = El<EdgeSourceQUADZC<AS<QuadratureSF<uchar, FT>>, Zc>>;
  using SqlgfEven = El<EdgeSourceQUADZC<AS<QuadratureLGF<uchar, FT>>, Zc>>;
  /// @}

  /// @brief Phase congruency.
  /// @{
  using Pclg = El<EdgeSourcePC<AS<PCLgf<uchar, FT>>, Nms4>>;
  using Pcsq = El<EdgeSourcePC<AS<PCSqf<uchar, FT>>, Nms4>>;
  using Pclsq = El<EdgeSourcePCLZC<AS<PCLSq<uchar, FT, FT>>, Zc4>>;
  using Pclsqf = El<EdgeSourcePCLZC<AS<PCLSqf<uchar, FT>>, Zc4>>;
  /// @}

  /// @brief Other gradients.
  /// @{
  using Rmg = El<EdgeSourceGRAD<AS<RCMGradient<uchar, 1, short, int, FT>>, NmsInt4>>;
  using Rcmg = El<EdgeSourceGRAD<AS<RCMGradient<uchar, 3, short, int, FT>>, NmsInt4>>;
  /// @}
};

}  // namespace lsfm
