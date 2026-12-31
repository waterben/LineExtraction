//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
// The SUSAN gradient it uses is not: see third-party/contrib/imgproc_external/README.md.
//*****************************************************************************************
/// @file lsd_el_susan.hpp
/// @brief LsdEL with the SUSAN gradient.
///
/// The gradient wraps code for research use only, so a target that includes this
/// header is tagged `contrib`, and nothing under the MIT license includes it.

#pragma once

#include <imgproc/susan.hpp>
#include <lsd/lsd_el_variants.hpp>

namespace lsfm {

/// @brief The types of @ref ElVariants and the one with the SUSAN gradient.
/// @tparam FT Floating-point type
/// @tparam LPT Line point template
/// @tparam PT Point type for internal calculations
/// @tparam AS Turns each edge response filter into the type to use for it
template <class FT, template <class> class LPT = Vec2, class PT = LPT<int>, template <class> class AS = PlainFilter>
struct ElSusanVariants : ElVariants<FT, LPT, PT, AS> {
  /// @brief LsdEL with the SUSAN gradient.
  using Susan = typename ElVariants<FT, LPT, PT, AS>::template El<
      EdgeSourceGRAD<AS<SusanGradient<short, int, FT>>, typename ElVariants<FT, LPT, PT, AS>::NmsInt4>>;
};

}  // namespace lsfm
