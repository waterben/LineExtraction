//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file match_graph.hpp
/// @brief The host side of the switched matcher's device path: the graph from the candidates a device chose.
///
/// Internal to `lib_gpu`, and in an include directory so that its tests reach it without a device.

#pragma once

#include <gpu/matcher.hpp>

#include <optional>
#include <vector>

namespace lsfm {
namespace detail {

/// @brief Build the graph `FmBruteForce` fills, from the candidates chosen for each included query.
///
/// Each chosen pair's distance is `FdMat<float>::distance`, the CPU matcher's own. A query's matches are ordered by
/// distance, equal distances by candidate, and those farther than the maximum distance of the spec are dropped.
///
/// A device leaves out a pair whose distance is not a finite `float`, which the CPU matcher still returns, so a graph
/// built from fewer candidates would not be the CPU's: a missing candidate gives no graph.
///
/// @param queries Every query descriptor, one per row, `CV_32FC1`.
/// @param candidates Every candidate descriptor, one per row, `CV_32FC1`.
/// @param query_mask Per query, non-zero when it was matched; empty when every query was.
/// @param candidate_mask Per candidate, non-zero when it was considered; empty when every candidate was.
/// @param neighbors `CV_32SC1`, one row per included query: positions among the included candidates, negative
/// where the device found none.
/// @param spec The matcher's `k`, which the graph records, and its maximum distance.
/// @return The graph, with no match for an excluded query, or nothing where a position is negative.
/// @throws std::runtime_error When `neighbors` has another type, or another number of rows than included queries, or
/// names a position past the included candidates.
[[nodiscard]] std::optional<MatchGraph> graph_from_neighbors(const cv::Mat& queries,
                                                             const cv::Mat& candidates,
                                                             const std::vector<uchar>& query_mask,
                                                             const std::vector<uchar>& candidate_mask,
                                                             const cv::Mat& neighbors,
                                                             const MatcherSpec& spec);

}  // namespace detail
}  // namespace lsfm
