//*****************************************************************************************
/// \copyright (c) 2016-2026 Manuel Lange & Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file MotionLineFilter.hpp
/// @brief Motion-based line filtering for temporal correspondence.
/// Filters line matches based on pixel distance and angle constraints with binning optimization.

#pragma once

#include <geometry/line.hpp>
#include <lfd/FeatureMatcher.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <utility/option_manager.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace lsfm {

/// @brief Walk along a line and get pixels that are touched with floating-point accuracy.
/// @tparam FT Float type
/// @param x1 Start x coordinate
/// @param y1 Start y coordinate
/// @param x2 End x coordinate
/// @param y2 End y coordinate
/// @param pixel Output vector of (x, y) pixel coordinates touched by the line
template <class FT>
void pixelOfLine(FT x1, FT y1, FT x2, FT y2, std::vector<std::pair<int, int>>& pixel) {
  if (x1 > x2) {
    std::swap(x1, x2);
    std::swap(y1, y2);
  }

  if (x1 < 0) x1 = FT(0);
  if (y1 < 0) y1 = FT(0);
  if (x2 < 0) x2 = FT(0);
  if (y2 < 0) y2 = FT(0);

  FT dirX = x2 - x1;
  FT dirY = y2 - y1;

  FT currX = x1, currY = y1;

  int prevX = static_cast<int>(std::floor(currX));
  int prevY = static_cast<int>(std::floor(currY));
  pixel.push_back(std::pair<int, int>(prevX, prevY));

  if (dirY < 0) {
    while (prevX < static_cast<int>(std::floor(x2)) || prevY > static_cast<int>(std::floor(y2))) {
      FT xStep, yStep;

      if (std::floor(currX) == std::floor(x2) || dirX == 0) {
        xStep = std::numeric_limits<FT>::max();
      } else {
        xStep = static_cast<FT>(std::abs((std::floor(currX + 1.0) - currX) / dirX));
      }
      if (std::floor(currY) == std::floor(y2) || dirY == 0) {
        yStep = std::numeric_limits<FT>::max();
      } else {
        yStep = std::max((currY == static_cast<FT>(std::floor(currY)) ? currY - static_cast<FT>(1)
                                                                      : static_cast<FT>(std::floor(currY))),
                         y2);
        yStep = std::abs((yStep - currY) / dirY);
      }

      if (xStep > yStep) {
        currX += yStep * dirX;
        currY = std::max((currY == static_cast<FT>(std::floor(currY)) ? currY - static_cast<FT>(1)
                                                                      : static_cast<FT>(std::floor(currY))),
                         y2);

        prevX = static_cast<int>(std::floor(currX));
        // dont jump two borders at once
        if (static_cast<int>(std::floor(currY)) == prevY) {
          prevY = static_cast<int>(std::floor(currY - 1));
        } else {
          prevY = static_cast<int>(std::floor(currY));
        }

      } else {
        currX = static_cast<FT>(std::floor(currX + 1.0));
        currY += xStep * dirY;

        prevX = static_cast<int>(std::floor(currX));
        prevY = static_cast<int>(std::floor(currY));
      }
      pixel.push_back(std::pair<int, int>(prevX, prevY));
    }
  } else {
    while (prevX < static_cast<int>(std::floor(x2)) || prevY < static_cast<int>(std::floor(y2))) {
      FT xStep, yStep;

      if (std::floor(currX) == std::floor(x2) || dirX == 0) {
        xStep = std::numeric_limits<FT>::max();
      } else {
        xStep = static_cast<FT>(std::abs((std::floor(currX + 1.0) - currX) / dirX));
      }
      if (std::floor(currY) == std::floor(y2)) {
        yStep = std::numeric_limits<FT>::max();
      } else {
        yStep = static_cast<FT>(std::abs((std::floor(currY + 1.0) - currY) / dirY));
      }

      if (xStep > yStep) {
        currX += yStep * dirX;
        currY = static_cast<FT>(std::floor(currY + 1.0));

        prevX = static_cast<int>(std::floor(currX));
        prevY = static_cast<int>(std::floor(currY));
      } else {
        currX = static_cast<FT>(std::floor(currX + 1.0));
        currY += xStep * dirY;

        prevX = static_cast<int>(std::floor(currX));
        prevY = static_cast<int>(std::floor(currY));
      }
      pixel.push_back(std::pair<int, int>(prevX, prevY));
    }
  }
}

/// @brief Calculate the neighboring bins to a set of bins.
/// Expands a set of bin coordinates by including all bins within the specified
/// search range, avoiding duplicates.
/// @tparam nrBinsX Number of bins along the X axis
/// @tparam nrBinsY Number of bins along the Y axis (defaults to nrBinsX)
/// @param pixel Input vector of bin coordinates
/// @param pixelNeighbors Output vector of neighboring bin coordinates
/// @param searchRange Number of bins to expand in each direction
template <int nrBinsX, int nrBinsY = nrBinsX>
void getNeighbouringBins(const std::vector<std::pair<int, int>>& pixel,
                         std::vector<std::pair<int, int>>& pixelNeighbors,
                         const int searchRange) {
  std::array<std::vector<char>, static_cast<size_t>(nrBinsX)> used;
  for (auto& column : used) column.assign(static_cast<size_t>(nrBinsY), 0);

  for_each(pixel.begin(), pixel.end(), [&used, &searchRange, &pixelNeighbors](const std::pair<int, int>& p) {
    for (int x = std::max(0, p.first - searchRange); x <= std::min(nrBinsX - 1, p.first + searchRange); ++x) {
      for (int y = std::max(0, p.second - searchRange); y <= std::min(nrBinsY - 1, p.second + searchRange); ++y) {
        char& mark = used.at(static_cast<size_t>(x)).at(static_cast<size_t>(y));
        if (mark == 0) {
          mark = 1;
          pixelNeighbors.push_back(std::pair<int, int>(x, y));
        }
      }
    }
  });
}

/// @brief Get the cells of an image that a line touches.
///
/// The image is divided into nrBins by nrBins cells. The part of a line up to one cell outside the image counts in the
/// nearest cells at the border, because a line there is a neighbor of the lines in them. A line that lies farther
/// outside, or an end of which is not a finite number, has no cells. A point is a line with two equal ends.
/// @tparam nrBins Number of cells along each side of the image
/// @tparam FT Float type
/// @param beg One end of the line in pixels
/// @param end The other end
/// @param width Width of the image in pixels, above 0
/// @param height Height of the image in pixels, above 0
/// @param cells Output vector of (x, y) cells, which are appended; all lie in [0, nrBins - 1]
template <int nrBins, class FT>
void cellsOfLine(const lsfm::Vec2<FT>& beg,
                 const lsfm::Vec2<FT>& end,
                 int width,
                 int height,
                 std::vector<std::pair<int, int>>& cells) {
  // in units of cells, with one cell around the image, so that the image starts at 1
  const FT bins = static_cast<FT>(nrBins), limit = static_cast<FT>(nrBins + 2);
  const FT x1 = beg.x() / static_cast<FT>(width) * bins + 1, y1 = beg.y() / static_cast<FT>(height) * bins + 1;
  const FT x2 = end.x() / static_cast<FT>(width) * bins + 1, y2 = end.y() / static_cast<FT>(height) * bins + 1;
  if (!std::isfinite(x1) || !std::isfinite(y1) || !std::isfinite(x2) || !std::isfinite(y2)) return;

  const FT dx = x2 - x1, dy = y2 - y1;
  FT from = 0, to = 1;
  if (!detail::clipRange(x1, dx, FT(0), limit, from, to) || !detail::clipRange(y1, dy, FT(0), limit, from, to)) return;

  const size_t first = cells.size();
  pixelOfLine(from > 0 ? x1 + from * dx : x1, from > 0 ? y1 + from * dy : y1, to < 1 ? x1 + to * dx : x2,
              to < 1 ? y1 + to * dy : y2, cells);
  std::for_each(cells.begin() + static_cast<std::ptrdiff_t>(first), cells.end(), [](std::pair<int, int>& c) {
    c.first = std::min(std::max(c.first - 1, 0), nrBins - 1);
    c.second = std::min(std::max(c.second - 1, 0), nrBins - 1);
  });
}


/// @brief Motion-based line filter using spatial binning and angle constraints.
/// Uses binning and x-axis sorting with constraints to filter out bad line
/// match candidates for temporal line correspondence.
/// @tparam FT Floating-point type
/// @tparam GV Geometric vector type (container of line segments)
/// @tparam bins Number of spatial bins per axis (default: 12)
/// @tparam angleBins Number of angular bins (default: 12)
/// @tparam DM Descriptor match type (default: DescriptorMatch<FT>)
template <class FT, class GV, unsigned int bins = 12, unsigned int angleBins = 12, class DM = DescriptorMatch<FT>>
class MotionLineFilter : public FeatureFilter<FT>, public OptionManager {
  /// @brief Maximum pixel distance for correspondence and angle threshold (degrees).
  FT maxPixelDist_, angleTh_;
  /// @brief Image dimensions (height and width) for bin calculation.
  int height_, width_;

  /// @brief Internal storage for line segment data used during filtering.
  struct LineData {
    /// @brief Construct a LineData instance.
    /// @param b Start point of the line segment
    /// @param e End point of the line segment
    /// @param a Angle of the line segment in degrees
    /// @param s Scale factor of the line segment
    LineData(const lsfm::Vec2<FT>& b = lsfm::Vec2<FT>(), const lsfm::Vec2<FT>& e = lsfm::Vec2<FT>(), FT a = 0, FT s = 0)
        : beg(b), end(e), angle(a), scale(s) {}

    lsfm::Vec2<FT> beg, end;  ///< @brief Start and end points of the line segment.
    FT angle, scale;          ///< @brief Angle (degrees) and scale factor.
  };


  /// @brief Cached line data for new and old (previous) frames.
  std::vector<LineData> newLines_, oldLines_;

  /// @brief 3D bin array indexed by [angleBin][xBin][yBin] storing candidate line indices.
  std::array<std::array<std::array<std::vector<int>, bins>, bins>, angleBins> bins_;

 public:
  /// @brief Floating-point type used for computations.
  typedef FT float_type;
  /// @brief Container type for geometric line data.
  typedef GV geometric_vector;
  /// @brief Line segment type used as geometric primitive.
  typedef LineSegment<FT> geometric_type;

  /*
          struct Motion {
              Motion(const FT xDir = 0, const FT yDir = 0) : x(xDir), y(yDir) {}

              FT x, y;
          };
  */
  /// @brief Construct a MotionLineFilter with given constraints.
  /// @param maxPixDist Maximum pixel distance for line correspondence, 0 = no limit; a pair is
  /// rejected when both its start points and its end points are farther apart
  /// @param angleTh Angle threshold in degrees for filtering
  /// @param width Image width in pixels
  /// @param height Image height in pixels
  MotionLineFilter(FT maxPixDist = 200, FT angleTh = 5, int width = 0, int height = 0)
      : maxPixelDist_(maxPixDist),
        angleTh_(angleTh),
        height_(height),
        width_(width),
        newLines_(),
        oldLines_(),
        bins_() {
    CV_Assert(height_ >= 0 && width_ >= 0);

    std::string type = (sizeof(float_type) > 4 ? "double" : "float");
    this->options_.push_back(OptionManager::OptionEntry(
        "maxPixelDist", maxPixDist, type, "Maximal distance between two corresponding lines (0 = no limit)."));
    // this->options_.push_back(OptionManager::OptionEntry("minOverlap", minOverlap, type, "Minimal Y overlap between
    // two corresponding lines."));
  }

  /// @brief Train the filter with new and old line sets.
  /// @param newLines Line segments from the current frame
  /// @param oldLines Line segments from the previous frame
  void train(const GV& newLines, const GV& oldLines) {
    trainSide(newLines, newLines_);
    trainSide(oldLines, oldLines_);
    // motionEstimate_ = motionEstimate;
  }

  /// @brief Filter a candidate match based on distance and angle similarity.
  ///
  /// The distance is measured from the lines given to train(), or in create() from the previous
  /// lines after the expected movement.
  /// @param nfIdx Index of the line in the new frame
  /// @param ofIdx Index of the line in the old frame
  /// @return True if the match should be rejected, false if accepted
  bool filter(int nfIdx, int ofIdx) const override {
    const LineData& nd = newLines_[static_cast<size_t>(nfIdx)];
    const LineData& od = oldLines_[static_cast<size_t>(ofIdx)];

    // one near end is enough, because a detector often finds only a part of the same line
    if (maxPixelDist_ > 0 && tooFar(nd.beg, od.beg) && tooFar(nd.end, od.end)) return true;

    // skip lines with unsimilar orientations; angles meet at 0 and 360 degrees
    FT adiff = std::abs(nd.angle - od.angle);
    if (adiff > 180) adiff = 360 - adiff;
    return adiff > angleTh_;
  }


  /// @brief Track lines using average 2D image movement estimation.
  ///
  /// A pair needs lines in the same or in neighboring cells of the image, see cellsOfLine(). A line may leave the
  /// image, before and after the expected movement; one that lies more than one cell outside has no pairs.
  /// @tparam FMV Feature match vector type
  /// @tparam MV Match count vector type
  /// @param newLines Current frame line segments
  /// @param previousLines Previous frame line segments
  /// @param avgMovement Average (x, y) movement between frames
  /// @param matches Output vector of line matches
  /// @param nm Output match count per new line
  /// @param pm Output match count per previous line
  template <class FMV, class MV>
  void create(
      const GV& newLines, const GV& previousLines, const std::pair<FT, FT>& avgMovement, FMV& matches, MV& nm, MV& pm) {
    // the cells need the size of the image
    CV_Assert(width_ > 0 && height_ > 0);
    matches.clear();
    matches.reserve(newLines.size() * previousLines.size() / 10);

    nm.resize(newLines.size(), 0);
    pm.resize(previousLines.size(), 0);

    // calculate predicted positions
    // GV predictions;
    std::vector<LineSegment<FT>> predictions;
    predictions.reserve(previousLines.size());
    for (size_t i = 0; i < previousLines.size(); ++i) {
      predictions.push_back(LineSegment<FT>(lsfm::Vec2<FT>(previousLines.at(i).startPoint().x() + avgMovement.first,
                                                           previousLines.at(i).startPoint().y() + avgMovement.second),
                                            lsfm::Vec2<FT>(previousLines.at(i).endPoint().x() + avgMovement.first,
                                                           previousLines.at(i).endPoint().y() + avgMovement.second)));
    }

    // clear bins
    for_each(bins_.begin(), bins_.end(), [&newLines](std::array<std::array<std::vector<int>, bins>, bins>& bs) {
      for_each(bs.begin(), bs.end(), [&newLines](std::array<std::vector<int>, bins>& b) {
        for_each(b.begin(), b.end(), [&newLines](std::vector<int>& v) {
          v.clear();
          v.reserve(newLines.size() / bins);
        });
      });
    });

    trainSide(newLines, newLines_);
    trainSideAndBins(predictions, oldLines_);

    std::vector<char> pIdxList;
    size_t pSize = previousLines.size();
    pIdxList.reserve(pSize);

    const int angleBinCount = static_cast<int>(angleBins);
    const int size = static_cast<int>(newLines_.size());
    for (int nIdx = 0; nIdx < size; ++nIdx) {
      const LineData ld = newLines_[static_cast<size_t>(nIdx)];
      pIdxList.assign(pSize, 0);

      std::vector<std::pair<int, int>> pixel, pixelNeighbors;
      cellsOfLine<static_cast<int>(bins)>(ld.beg, ld.end, width_, height_, pixel);
      int searchRange = 1;
      getNeighbouringBins<static_cast<int>(bins)>(pixel, pixelNeighbors, searchRange);

      // loop through same and neighboring angle-bins
      int aBinIdx = angleBin(ld.angle);
      for (int bidx = -1; bidx <= 1; ++bidx) {
        const int currABin = (aBinIdx + bidx + angleBinCount) % angleBinCount;
        std::array<std::array<std::vector<int>, bins>, bins>& aBin = this->bins_[static_cast<size_t>(currABin)];

        for_each(pixelNeighbors.begin(), pixelNeighbors.end(),
                 [this, &aBin, &nIdx, &matches, &pIdxList, &nm, &pm](std::pair<int, int>& p) {
                   std::vector<int>& bin = aBin.at(static_cast<size_t>(p.first)).at(static_cast<size_t>(p.second));
                   for_each(bin.begin(), bin.end(), [this, &matches, &pIdxList, &nIdx, &nm, &pm](int pIdx) {
                     char& used = pIdxList[static_cast<size_t>(pIdx)];
                     if (!used && !this->filter(nIdx, pIdx)) {
                       matches.push_back(typename FMV::value_type(nIdx, pIdx));
                       ++nm[static_cast<size_t>(nIdx)];
                       ++pm[static_cast<size_t>(pIdx)];
                       used = 1;
                     }
                   });
                 });
      }
    }
  }

 protected:
  /// @brief Apply an option: maxPixelDist, the largest distance of two corresponding lines.
  /// @param name Option name
  /// @param value New option value; one out of range is ignored
  void setOptionImpl(const std::string& name, double value) override {
    if (name == "maxPixelDist" && value >= 0 && value <= std::numeric_limits<FT>::max()) {
      maxPixelDist_ = static_cast<FT>(value);
      this->options_[0].value = maxPixelDist_;
    }
  }

 private:
  /// @brief Test two end points against the largest distance.
  /// @param a End point of a line
  /// @param b The same end of the other line
  /// @return True if they are farther apart than maxPixelDist
  bool tooFar(const lsfm::Vec2<FT>& a, const lsfm::Vec2<FT>& b) const {
    return std::hypot(a.x() - b.x(), a.y() - b.y()) > maxPixelDist_;
  }

  /// @brief Angular bin of a line.
  /// @param angle Angle of the line in degrees, [0, 360]
  /// @return Index of the bin
  static int angleBin(FT angle) {
    constexpr unsigned int width = 360 / angleBins;
    // unsigned, so that the index stays in range for any angle
    const unsigned int bin = static_cast<unsigned int>(static_cast<int>(angle / static_cast<FT>(width)));
    return static_cast<int>(bin % angleBins);
  }

  /// @brief Extract line data from a set of line segments.
  /// @param lines Input line segments
  /// @param data Output vector of extracted LineData
  inline void trainSide(const GV& lines, std::vector<LineData>& data) {
    data.clear();
    data.reserve(lines.size());
    for_each(lines.begin(), lines.end(), [&](const geometric_type& line) {
      data.push_back(LineData(line.startPoint(), line.endPoint(), line.anglef()));
    });
  }

  /// @brief Extract line data and populate spatial bins for a set of lines.
  /// @param lines Input line segments (potentially projected)
  /// @param data Output vector of extracted LineData
  inline void trainSideAndBins(std::vector<LineSegment<FT>>& lines, std::vector<LineData>& data) {
    // clear line data
    data.clear();
    data.reserve(lines.size());
    // clear bins
    for_each(bins_.begin(), bins_.end(), [&lines](std::array<std::array<std::vector<int>, bins>, bins>& bs) {
      for_each(bs.begin(), bs.end(), [&lines](std::array<std::vector<int>, bins>& b) {
        for_each(b.begin(), b.end(), [&lines](std::vector<int>& v) {
          v.clear();
          v.reserve(lines.size() / bins);
        });
      });
    });

    int size = static_cast<int>(lines.size());
    for (int idx = 0; idx != size; ++idx) {
      const geometric_type& line = lines[static_cast<size_t>(idx)];
      LineData ld(line.startPoint(), line.endPoint(), line.anglef(), std::abs(1 / line.normalX()));
      data.push_back(ld);

      std::array<std::array<std::vector<int>, bins>, bins>& qbins =
          this->bins_[static_cast<size_t>(angleBin(ld.angle))];

      std::vector<std::pair<int, int>> pixel;

      // just getting the bins, not the neighbors, neighbors are calculated in the calling function for the other set
      cellsOfLine<static_cast<int>(bins)>(ld.beg, ld.end, width_, height_, pixel);

      for_each(pixel.begin(), pixel.end(), [&qbins, &idx](std::pair<int, int>& p) {
        qbins.at(static_cast<size_t>(p.first)).at(static_cast<size_t>(p.second)).push_back(idx);
      });


      /*
      int start = static_cast<int>(ld.beg.y() / bstep_h), end = static_cast<int>(ld.end.y() / bstep_h);

      if (start > end)
          std::swap(start,end);
      ++end;

      if (end > bins)
          end = bins;

      if (end < 0)
          end = 0;

      if (start > bins)
          start = bins;

      if (start < 0)
          start = 0;


      for (; start < end; ++start) {
          qbins[start].push_back(idx);
      }
      */
    }
  }

  // Motion motionEstimate_;
};


}  // namespace lsfm
