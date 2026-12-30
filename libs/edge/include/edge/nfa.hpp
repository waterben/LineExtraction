//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
// The functions log_gamma_lanczos, log_gamma_windschitl, equal and log_nfaNT in NfaBinom are adapted
// from binomial_nfa by Rafael Grompone von Gioi
// (https://github.com/rafael-grompone-von-gioi/binomial_nfa), which is distributed under this license:
//
// Copyright (c) 2007-2021 rafael grompone von gioi <grompone@gmail.com>
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//*****************************************************************************************
/// @file nfa.hpp
/// @brief Number of False Alarms (NFA) validation for edge segments.
/// Provides statistical tests (contrast, binomial) to validate edge segments based on
/// the number of expected false alarms under random distribution assumptions.

#pragma once

#include <edge/edge_segment.hpp>
#include <edge/edge_source.hpp>
#include <geometry/line.hpp>

#include <algorithm>
#include <map>
#include <vector>

namespace lsfm {

/// @brief NFA (Number of False Alarms) validation using contrast criterion.
/// Validates edge segments by comparing their minimum magnitude contrast
/// against a statistical model to filter false alarms.
/// @tparam MT Magnitude element type
/// @tparam FT Floating-point type for NFA computation
/// @tparam PT Point type
/// @tparam MAP Histogram map type (default: std::map)
template <class MT, class FT, class PT, class MAP = std::map<MT, FT> >
class NfaContrast : public ValueManager {
  cv::Mat E_;
  mutable int Nl_;
  mutable MAP h_;
  FT log_e_;

  void eval(const EdgeSegment& seg, const std::vector<PT>& points, EdgeSegmentVector& v, std::vector<FT>& n) const {
    MT u = min_value(seg, points);
    FT vnfa = log_nfa(seg.size(), h_[u], Nl_);
    if (vnfa > log_e_) {
      v.push_back(seg);
      n.push_back(vnfa);
      return;
    }

    size_t lpos = seg.begin(), e = seg.end();
    while (lpos != e && get<MT>(E_, points[lpos]) == u) ++lpos;
    size_t b = lpos;
    for (; b != e; ++b) {
      if (get<MT>(E_, points[b]) == u) {
        eval(EdgeSegment(lpos, b, seg.flags() & ES_REVERSE), points, v, n);
        lpos = b + 1;
        while (lpos != e && get<MT>(E_, points[lpos]) == u) ++lpos;
        b = lpos - 1;
      }
    }

    if (b != lpos) eval(EdgeSegment(lpos, b, seg.flags() & ES_REVERSE), points, v, n);
  }

  MT min_value(const EdgeSegment& seg, const std::vector<PT>& points) const {
    MT u = std::numeric_limits<MT>::max();
    for (size_t i = seg.begin(); i != seg.end(); ++i) u = std::min(u, get<MT>(this->E_, points[i]));
    return u;
  }

  void init() {
    this->add("nfa_log_e", std::bind(&NfaContrast<MT, FT, PT, MAP>::valueLogEps, this, std::placeholders::_1),
              "Epsilon -log10(e).");
  }

 public:
  /// @brief Vector of points.
  typedef std::vector<PT> PointVector;

  /// @brief Construct a validator without a contrast map.
  ///
  /// @param log_e Significance threshold, -log10 of epsilon
  NfaContrast(FT log_e = 0) : E_(), Nl_(0), h_(), log_e_(log_e) { init(); }

  /// @brief Construct with a threshold of 0, then apply named parameter values.
  ///
  /// @param options Parameter names and values to set
  NfaContrast(const ValueManager::NameValueVector& options) : E_(), Nl_(0), h_(), log_e_(0) {
    init();
    this->value(options);
  }

  /// @brief Construct with a threshold of 0, then apply named parameter values.
  ///
  /// @param options Parameter names and values to set
  NfaContrast(ValueManager::InitializerList options) : E_(), Nl_(0), h_(), log_e_(0) {
    init();
    this->value(options);
  }

  /// @brief Construct a validator for a contrast map, leaving its statistics to the first evaluation.
  ///
  /// @param E Contrast (gradient magnitude) map of type MT; the data is shared, not copied
  /// @param log_e Significance threshold, -log10 of epsilon
  NfaContrast(const cv::Mat& E, FT log_e) : E_(E), Nl_(0), h_(), log_e_(log_e) { init(); }

  /// @brief Construct a validator and compute the statistics of a contrast map and a set of segments.
  ///
  /// @param E Contrast (gradient magnitude) map of type MT; the data is shared, not copied
  /// @param segs Segments whose pieces make up the number of tests
  /// @param log_e Significance threshold, -log10 of epsilon
  NfaContrast(const cv::Mat& E, const EdgeSegmentVector& segs, FT log_e)
      : E_(E), Nl_(getNl(segs)), h_(), log_e_(log_e) {
    init();
    getH(E, h_);
  }

  /// @brief Get or set the significance threshold via value interface.
  ///
  /// @param e Value object with the new value; Value::NAV() only reads
  /// @return The threshold, -log10 of epsilon, after the change if one was made
  Value valueLogEps(const Value& e = Value::NAV()) {
    if (e.type()) log_eps(e.get<FT>());
    return log_e_;
  }

  /// @brief Get the significance threshold.
  ///
  /// @return -log10 of epsilon; a segment has to exceed it to be accepted
  FT log_eps() const { return log_e_; }

  /// @brief Set the significance threshold.
  ///
  /// @param log_e -log10 of epsilon
  void log_eps(FT log_e) { log_e_ = log_e; }

  /// @brief Get epsilon, the number of false alarms a segment has to stay below.
  ///
  /// @return 10 to the power of -log_eps()
  FT epsilon() const { return std::pow(static_cast<FT>(10), -log_e_); }

  /// @brief Set epsilon.
  ///
  /// @param e Number of false alarms a segment has to stay below, more than 0
  void epsilon(FT e) { log_e_ = -std::log10(e); }

  /// @brief Replace the contrast map; the statistics stay as they are.
  ///
  /// @param E Contrast map of type MT; the data is shared, not copied
  void update(const cv::Mat& E) { E_ = E; }

  /// @brief Take the contrast map from a gradient; the statistics stay as they are.
  ///
  /// @tparam GRAD Gradient type with magnitude()
  /// @param grad Processed gradient
  template <class GRAD>
  void update(const GRAD& grad) {
    E_ = grad.magnitude();
  }

  /// @brief Take the contrast map from an edge source; the statistics stay as they are.
  ///
  /// @param esource Processed edge source
  void update(const EdgeSourceI& esource) { E_ = esource.magnitude(); }

  /// @brief Replace the contrast map and compute its statistics for a set of segments.
  ///
  /// @param E Contrast map of type MT; the data is shared, not copied
  /// @param segs Segments whose pieces make up the number of tests
  void update(const cv::Mat& E, const EdgeSegmentVector& segs) {
    E_ = E;
    Nl_ = getNl(segs);
    getH(E, h_);
  }


  /// @brief Significance of one segment, from its lowest contrast, with the current statistics.
  ///
  /// @param seg Segment to rate
  /// @param points Points the segment refers to
  /// @return -log10 of the number of false alarms
  inline FT eval(const EdgeSegment& seg, const PointVector& points) const {
    return log_nfa(seg.size(), h_[min_value(seg, points)], Nl_);
  }

  /// @brief Same as eval() without a direction: contrast does not depend on it.
  ///
  /// @param seg Segment to rate
  /// @param points Points the segment refers to
  /// @return -log10 of the number of false alarms
  inline FT eval(const EdgeSegment& seg, const PointVector& points, FT) const {
    return log_nfa(seg.size(), h_[min_value(seg, points)], Nl_);
  }

  /// @brief Same as eval() without a line: contrast does not depend on it.
  ///
  /// @param seg Segment to rate
  /// @param points Points the segment refers to
  /// @return -log10 of the number of false alarms
  inline FT eval(const EdgeSegment& seg, const PointVector& points, const Line<FT>&) const {
    return log_nfa(seg.size(), h_[min_value(seg, points)], Nl_);
  }

  /// @brief Significance of each segment.
  ///
  /// @param in Segments to rate
  /// @param points Points the segments refer to
  /// @param[out] n One value per segment, -log10 of the number of false alarms
  /// @param update Whether to compute the statistics for these segments first; otherwise the current ones are used
  void eval(const EdgeSegmentVector& in, const PointVector& points, std::vector<FT>& n, bool update = true) const {
    if (update) {
      Nl_ = getNl(in);
      getH(E_, h_);
    }

    n.clear();
    n.reserve(in.size());

    for_each(in.begin(), in.end(),
             [&n, &points, this](const EdgeSegment& seg) { n.push_back(this->eval(seg, points)); });
  }

  /// @brief Significance of each segment of a detector.
  ///
  /// @tparam DT Magnitude type of the detector
  /// @param in Detector with its segments and points
  /// @param[out] n One value per segment, -log10 of the number of false alarms
  /// @param update Whether to compute the statistics for these segments first; otherwise the current ones are used
  template <class DT>
  inline void eval(const EsdBase<DT, PT>& in, std::vector<FT>& n, bool update = true) const {
    eval(in.segments(), in.points(), n, update);
  }

  /// @brief Significance of each segment; takes reference directions for the sake of the interface of NfaBinom.
  ///
  /// @param in Segments to rate
  /// @param points Points the segments refer to
  /// @param[out] n One value per segment, -log10 of the number of false alarms
  /// @param update Whether to compute the statistics for these segments first; otherwise the current ones are used
  inline void eval(const EdgeSegmentVector& in,
                   const PointVector& points,
                   std::vector<FT>&,
                   std::vector<FT>& n,
                   bool update = true) const {
    eval(in, points, n, update);
  }

  /// @brief Significance of each segment of a detector; the reference directions are ignored.
  ///
  /// @tparam DT Magnitude type of the detector
  /// @param in Detector with its segments and points
  /// @param[out] n One value per segment, -log10 of the number of false alarms
  /// @param update Whether to compute the statistics for these segments first; otherwise the current ones are used
  template <class DT>
  inline void eval(const EsdBase<DT, PT>& in, std::vector<FT>&, std::vector<FT>& n, bool update = true) const {
    eval(in.segments(), in.points(), n, update);
  }

  /// @brief Significance of each segment; takes lines for the sake of the interface of NfaBinom.
  ///
  /// @tparam LV Vector of lines
  /// @param in Segments to rate
  /// @param points Points the segments refer to
  /// @param[out] n One value per segment, -log10 of the number of false alarms
  /// @param update Whether to compute the statistics for these segments first; otherwise the current ones are used
  template <class LV>
  inline void evalLV(
      const EdgeSegmentVector& in, const PointVector& points, const LV&, std::vector<FT>& n, bool update = true) const {
    eval(in, points, n, update);
  }

  /// @brief Keep the significant parts of segments.
  ///
  /// A segment that is not significant is cut at the pixels with its lowest contrast, and the parts are rated again.
  /// Parts keep only the reverse flag.
  ///
  /// @param in Segments to validate
  /// @param points Points the segments refer to
  /// @param[out] out Significant segments, as ranges of points
  /// @param[out] n One value per segment of out, -log10 of the number of false alarms
  /// @param update Whether to compute the statistics for these segments first; otherwise the current ones are used
  void eval(const EdgeSegmentVector& in,
            const PointVector& points,
            EdgeSegmentVector& out,
            std::vector<FT>& n,
            bool update = true) const {
    if (update) {
      Nl_ = getNl(in);
      getH(E_, h_);
    }

    out.clear();
    out.reserve(in.size());
    n.clear();
    n.reserve(in.size());

    for_each(in.begin(), in.end(),
             [&out, &n, &points, this](const EdgeSegment& seg) { this->eval(seg, points, out, n); });
  }

  /// @brief Keep the significant parts of a detector's segments.
  ///
  /// @tparam DT Magnitude type of the detector
  /// @param in Detector with its segments and points
  /// @param[out] out Significant segments, as ranges of the detector's points
  /// @param[out] n One value per segment of out, -log10 of the number of false alarms
  /// @param update Whether to compute the statistics for these segments first; otherwise the current ones are used
  template <class DT>
  inline void eval(const EsdBase<DT, PT>& in, EdgeSegmentVector& out, std::vector<FT>& n, bool update = true) const {
    eval(in.segments(), in.points(), out, n, update);
  }

  /// @brief Number of tests: the sum of size * (size - 1) / 2 over the segments.
  ///
  /// @param segs Segments
  /// @return Number of pieces that could be tested
  static inline int getNl(const EdgeSegmentVector& segs) {
    int ret = 0;
    for_each(segs.begin(), segs.end(),
             [&ret](const EdgeSegment& seg) { ret += static_cast<int>(seg.size() * (seg.size() - 1)) / 2; });
    return ret;
  }

  /// @brief Count the non-zero pixels of a contrast map.
  ///
  /// @param E Contrast map of type MT, continuous
  /// @return Number of non-zero pixels
  static inline int getC(const cv::Mat& E) {
    int C = 0;
    const MT* p = E.ptr<MT>();
    const MT* pe = p + E.rows * E.cols;
    for (; p != pe; ++p) {
      if (*p != 0) ++C;
    }
    return C;
  }

  /// @brief Number of pixels with at least a given contrast, divided by a given count.
  ///
  /// @param E Contrast map of type MT, continuous
  /// @param C Divisor, the number of non-zero pixels
  /// @param u Contrast
  /// @return Share of the pixels
  static inline FT getH(const cv::Mat& E, int C, MT u) {
    int cE = 0;
    const MT* p = E.ptr<MT>();
    const MT* pe = p + E.rows * E.cols;
    for (; p != pe; ++p) {
      if (*p >= u) ++cE;
    }
    return static_cast<FT>(cE) / C;
  }


  /// @brief Share of the non-zero pixels with at least a given contrast.
  ///
  /// @param E Contrast map of type MT, continuous
  /// @param u Contrast
  /// @return Share of the pixels
  static inline FT getH(const cv::Mat& E, MT u) {
    int C = 0, cE = 0;
    const MT* p = E.ptr<MT>();
    const MT* pe = p + E.rows * E.cols;
    for (; p != pe; ++p) {
      if (*p != 0) ++C;
      if (*p >= u) ++cE;
    }
    return static_cast<FT>(cE) / C;
  }

  /// @brief Table of getH() for every contrast from 0 to a maximum.
  ///
  /// @param E Contrast map of a non-negative integral type, continuous
  /// @param max Largest contrast in E
  /// @param[out] ret Entry u is the number of pixels with at least u, divided by the number of non-zero pixels
  static inline void getH(const cv::Mat& E, MT max, std::vector<FT>& ret) {
    ret.clear();
    ret.resize(static_cast<size_t>(max) + 1, 0);

    const MT* p = E.ptr<MT>();
    const MT* pe = p + E.rows * E.cols;
    // count values in E
    for (; p != pe; ++p) {
      ++ret[static_cast<size_t>(*p)];
    }
    // get number of non zero values in E as normalization factor
    FT n = 1 / (static_cast<FT>(E.rows * E.cols) - ret[0]);

    const FT* b = &ret[0];
    FT* e = &ret.back();
    // compute partial sums from back
    for (; e != b; --e) {
      e[-1] += *e;
    }

    // normalize
    for_each(ret.begin(), ret.end(), [&n](FT& v) { v *= n; });
  }

  /// @brief Table of getH() for every contrast from 0 to the largest one in the map.
  ///
  /// @param E Contrast map of a non-negative integral type, continuous
  /// @param[out] ret Table indexed by contrast
  static inline void getH(const cv::Mat& E, std::vector<FT>& ret) {
    double vmin, vmax;
    cv::minMaxIdx(E, &vmin, &vmax);
    getH(E, static_cast<MT>(vmax), ret);
  }

  /// @brief Table of getH() for the contrasts that occur in the map.
  ///
  /// @param E Contrast map of type MT, continuous
  /// @param[out] ret Share of the non-zero pixels with at least the contrast, per contrast
  static inline void getH(const cv::Mat& E, std::map<MT, FT>& ret) {
    ret.clear();

    const MT* p = E.ptr<MT>();
    const MT* pe = p + E.rows * E.cols;
    // count values in E
    for (; p != pe; ++p) {
      ++ret[*p];
    }

    FT n = 1;
    if (ret.find(0) != ret.end())
      n /= static_cast<FT>(E.rows * E.cols) - ret[0];
    else
      n /= static_cast<FT>(E.rows * E.cols);

    if (ret.size() > 1) {
      auto b = ret.rbegin(), e = ret.rend();
      auto b1 = b;
      ++b1;
      // compute partial sums from back
      for (; b1 != e; ++b, ++b1) {
        b1->second += b->second;
      }
    }

    // normalize
    for_each(ret.begin(), ret.end(), [&n](std::pair<const MT, FT>& v) { v.second *= n; });
  }


  /// @brief Number of false alarms of a segment: Nl * Hu^l.
  ///
  /// @param l Length of the segment
  /// @param Hu Share of the pixels with at least the segment's lowest contrast
  /// @param Nl Number of tests
  /// @return Number of false alarms
  static inline FT nfa(size_t l, FT Hu, int Nl) { return static_cast<FT>(Nl * std::pow(Hu, l)); }

  /// @brief Significance of a segment, -log10 of nfa().
  ///
  /// @param l Length of the segment
  /// @param Hu Share of the pixels with at least the segment's lowest contrast
  /// @param Nl Number of tests
  /// @return Significance
  static inline FT log_nfa(size_t l, FT Hu, int Nl) { return -std::log10(nfa(l, Hu, Nl)); }
};

/// @brief NFA validation using binomial test on aligned gradient orientations.
/// Validates edge segments by testing whether the number of aligned gradient
/// directions exceeds what would be expected by chance under binomial statistics.
/// @tparam GT Gradient element type
/// @tparam FT Floating-point type
/// @tparam PT Point type
template <class GT, class FT, class PT>
class NfaBinom : public ValueManager {
  static constexpr FT RELATIVE_ERROR_FACTOR_NFA = static_cast<FT>(100);
  static constexpr FT MY_LN10 = static_cast<FT>(2.30258509299404568402);

  cv::Mat matx_, maty_;
  FT range_, logNT_, log_e_, th_, p_;

  void eval(const EdgeSegment& seg, const std::vector<FT>& dirVec, EdgeSegmentVector& v, std::vector<FT>& n) const {
    int l = static_cast<int>(seg.size() - 1);
    if (l < 1) return;
    // too short to be accepted even with every step aligned, and so is each part of it
    if (!(log_nfaNT(l, l, p_, logNT_) > log_e_)) return;
    int k;
    size_t pos;

    FT r = range_ > 0 ? range_ : 360;
    max_dist(seg, dirVec, r, pos, k);

    FT vnfa = log_nfaNT(l, k, p_, logNT_);
    if (vnfa > log_e_) {
      v.push_back(seg);
      n.push_back(vnfa);
      return;
    }

    if (pos <= seg.begin() + 1) {
      if (pos + 1 < seg.end() - 1) eval(EdgeSegment(pos + 1, seg.end(), seg.flags() & ES_REVERSE), dirVec, v, n);
    } else if (pos >= seg.end() - 2) {
      if (pos - 1 > seg.begin()) eval(EdgeSegment(seg.begin(), pos, seg.flags() & ES_REVERSE), dirVec, v, n);
    } else {
      if (pos - 1 > seg.begin()) eval(EdgeSegment(seg.begin(), pos, seg.flags() & ES_REVERSE), dirVec, v, n);
      if (pos + 1 < seg.end() - 1) eval(EdgeSegment(pos + 1, seg.end(), seg.flags() & ES_REVERSE), dirVec, v, n);
    }
  }

  inline void max_dist(const EdgeSegment& seg, const std::vector<FT>& dirVec, FT r, size_t& pos, int& k) const {
    pos = seg.begin();
    FT m = 0;
    k = 0;
    size_t e = seg.end();
    FT last = dirVec[pos], tmp, ad;
    for (size_t i = seg.begin() + 1; i != e; ++i) {
      tmp = dirVec[i];
      ad = angleDiff(last, tmp, r);
      if (ad < th_) ++k;
      if (ad > m) {
        pos = i;
        m = ad;
      }
      last = tmp;
    }
  }

  void init() {
    this->add("nfa_log_e", std::bind(&NfaBinom<GT, FT, PT>::valueLogEps, this, std::placeholders::_1),
              "Epsilon -log10(e).");
    this->add("nfa_precision", std::bind(&NfaBinom<GT, FT, PT>::valuePrecision, this, std::placeholders::_1),
              "Precision for nfa.");
  }

 private:
  /// @brief Natural logarithm of the absolute value of the gamma function, by the Lanczos approximation.
  ///
  /// See http://www.rskey.org/gamma.htm
  /// The formula used is
  /// @f[
  /// \Gamma(x) = \frac{ \sum_{n=0}^{N} q_n x^n }{ \Pi_{n=0}^{N} (x+n) }
  /// (x+5.5)^{x+0.5} e^{-(x+5.5)}
  /// @f]
  /// so
  /// @f[
  /// \log\Gamma(x) = \log\left( \sum_{n=0}^{N} q_n x^n \right)
  /// + (x+0.5) \log(x+5.5) - (x+5.5) - \sum_{n=0}^{N} \log(x+n)
  /// @f]
  /// and
  /// q0 = 75122.6331530,
  /// q1 = 80916.6278952,
  /// q2 = 36308.2951477,
  /// q3 = 8687.24529705,
  /// q4 = 1168.92649479,
  /// q5 = 83.8676043424,
  /// q6 = 2.50662827511.
  ///
  /// @param x Argument
  /// @return Approximation of log of gamma(x)
  static FT log_gamma_lanczos(FT x) {
    static FT q[7] = {static_cast<FT>(75122.6331530), static_cast<FT>(80916.6278952), static_cast<FT>(36308.2951477),
                      static_cast<FT>(8687.24529705), static_cast<FT>(1168.92649479), static_cast<FT>(83.8676043424),
                      static_cast<FT>(2.50662827511)};
    FT a = (x + static_cast<FT>(0.5)) * std::log(x + static_cast<FT>(5.5)) - (x + static_cast<FT>(5.5));
    FT b = 0;
    int n;
    for (n = 0; n < 7; n++) {
      a -= std::log(x + static_cast<FT>(n));
      b += q[n] * std::pow(x, static_cast<FT>(n));
    }
    return a + std::log(b);
  }


  /// @brief Natural logarithm of the absolute value of the gamma function, by Windschitl's method.
  ///
  /// See http://www.rskey.org/gamma.htm
  /// The formula used is
  /// @f[
  /// \Gamma(x) = \sqrt{\frac{2\pi}{x}} \left( \frac{x}{e}
  /// \sqrt{ x\sinh(1/x) + \frac{1}{810x^6} } \right)^x
  /// @f]
  /// so
  /// @f[
  /// \log\Gamma(x) = 0.5\log(2\pi) + (x-0.5)\log(x) - x
  /// + 0.5x\log\left( x\sinh(1/x) + \frac{1}{810x^6} \right).
  /// @f]
  /// This formula is a good approximation when x > 15.
  ///
  /// @param x Argument
  /// @return Approximation of log of gamma(x)
  static inline FT log_gamma_windschitl(FT x) {
    return static_cast<FT>(0.918938533204673f) + (x - static_cast<FT>(0.5)) * std::log(x) - x +
           static_cast<FT>(0.5) * x *
               std::log(x * std::sinh(static_cast<FT>(1) / x) +
                        static_cast<FT>(1) / (static_cast<FT>(810) * std::pow(x, static_cast<FT>(6))));
  }

#define log_gamma(x) ((x) > 15.0 ? log_gamma_windschitl(x) : log_gamma_lanczos(x))
  /*
          static FT log_gamma(FT x) {
              return x > 15 ? log_gamma_windschitl(x) : log_gamma_lanczos(x);
          }
  */


 public:
  /// @brief Vector of points.
  typedef std::vector<PT> PointVector;

  /// @brief Construct a validator without direction data.
  ///
  /// @param log_e Significance threshold, -log10 of epsilon
  /// @param p Share of the angle range within which two directions count as aligned
  NfaBinom(FT log_e = 0, FT p = static_cast<FT>(1.0 / 8))
      : matx_(), maty_(), range_(0), logNT_(0), log_e_(log_e), th_(0), p_(p) {
    init();
  }

  /// @brief Construct with the default settings, then apply named parameter values.
  ///
  /// @param options Parameter names and values to set
  NfaBinom(const ValueManager::NameValueVector& options)
      : matx_(), maty_(), range_(0), logNT_(0), log_e_(0), th_(0), p_(static_cast<FT>(1.0 / 8)) {
    init();
    this->value(options);
  }

  /// @brief Construct with the default settings, then apply named parameter values.
  ///
  /// @param options Parameter names and values to set
  NfaBinom(ValueManager::InitializerList options)
      : matx_(), maty_(), range_(0), logNT_(0), log_e_(0), th_(0), p_(static_cast<FT>(1.0 / 8)) {
    init();
    this->value(options);
  }

  /// @brief Construct a validator for a direction map.
  ///
  /// @param dir Direction angle per pixel, type FT; the data is shared, not copied
  /// @param r Full circle in the units of dir, such as 360
  /// @param log_e Significance threshold, -log10 of epsilon
  /// @param p Share of the angle range within which two directions count as aligned
  NfaBinom(const cv::Mat& dir, FT r, FT log_e = 0, FT p = static_cast<FT>(1.0 / 8))
      : matx_(dir), maty_(), range_(r), logNT_(0), log_e_(log_e), th_(0), p_(p) {
    init();
    update(dir, r);
  }

  /// @brief Construct a validator for a gradient; directions are computed from it in degrees.
  ///
  /// @param gx Gradient in x direction, type GT; the data is shared, not copied
  /// @param gy Gradient in y direction, type GT; the data is shared, not copied
  /// @param log_e Significance threshold, -log10 of epsilon
  /// @param p Share of the angle range within which two directions count as aligned
  NfaBinom(const cv::Mat& gx, const cv::Mat& gy, FT log_e = 0, FT p = static_cast<FT>(1.0 / 8))
      : matx_(gx), maty_(gy), range_(0), logNT_(0), log_e_(log_e), th_(0), p_(p) {
    init();
    update(gx, gy);
  }

  /// @brief Get or set the significance threshold via value interface.
  ///
  /// @param e Value object with the new value; Value::NAV() only reads
  /// @return The threshold, -log10 of epsilon, after the change if one was made
  Value valueLogEps(const Value& e = Value::NAV()) {
    if (e.type()) log_eps(e.get<FT>());
    return log_e_;
  }

  /// @brief Get the significance threshold.
  ///
  /// @return -log10 of epsilon; a segment has to exceed it to be accepted
  FT log_eps() const { return log_e_; }

  /// @brief Set the significance threshold.
  ///
  /// @param log_e -log10 of epsilon
  void log_eps(FT log_e) { log_e_ = log_e; }

  /// @brief Get epsilon, the number of false alarms a segment has to stay below.
  ///
  /// @return 10 to the power of -log_eps()
  FT epsilon() const { return std::pow(static_cast<FT>(10), -log_e_); }

  /// @brief Set epsilon.
  ///
  /// @param e Number of false alarms a segment has to stay below, more than 0
  void epsilon(FT e) { log_e_ = -std::log10(e); }

  /// @brief Get or set the precision via value interface.
  ///
  /// @param p Value object with the new value; Value::NAV() only reads
  /// @return The precision, after the change if one was made
  Value valuePrecision(const Value& p = Value::NAV()) {
    if (p.type()) precision(p.get<FT>());
    return p_;
  }

  /// @brief Get the precision.
  ///
  /// @return Share of the angle range within which two directions count as aligned
  FT precision() const { return p_; }

  /// @brief Set the precision and the angle threshold that follows from it.
  ///
  /// @param p Share of the angle range, more than 0 and less than 1
  void precision(FT p) {
    p_ = p;
    th_ = range_ > 0 ? range_ * p : 360 * p;
  }

  /// @brief Get the angle threshold.
  ///
  /// @return precision() times the full circle, in the units of the direction data
  FT threshold() const { return th_; }

  /// @brief Take a new direction map and compute the number of tests from its size.
  ///
  /// @param dir Direction angle per pixel, type FT; the data is shared, not copied
  /// @param range Full circle in the units of dir
  void update(const cv::Mat& dir, FT range) {
    matx_ = dir;
    range_ = range;
    logNT_ = static_cast<FT>(2) * (std::log10(static_cast<FT>(dir.cols)) + std::log10(static_cast<FT>(dir.rows)));
    th_ = range * p_;
  }

  /// @brief Take a new gradient and compute the number of tests from its size.
  ///
  /// @param gx Gradient in x direction, type GT; the data is shared, not copied
  /// @param gy Gradient in y direction, type GT; the data is shared, not copied
  void update(const cv::Mat& gx, const cv::Mat& gy) {
    matx_ = gx;
    maty_ = gy;
    range_ = 0;
    logNT_ = static_cast<FT>(2) * (std::log10(static_cast<FT>(gx.cols)) + std::log10(static_cast<FT>(gx.rows)));
    th_ = 360 * p_;
  }

  /// @brief Take the x and y gradient of a gradient filter.
  ///
  /// @tparam GRAD Gradient type with gx() and gy()
  /// @param grad Processed gradient
  template <class GRAD>
  void update(const GRAD& grad) {
    update(grad.gx(), grad.gy());
  }

  /// @brief Take the x and y gradient of an edge source.
  ///
  /// @param esource Processed edge source
  void update(EdgeSourceI& esource) { update(esource.gx(), esource.gy()); }


  /// @brief Significance of a segment, from the alignment of each pixel's direction with the previous one.
  ///
  /// @param seg Segment to rate
  /// @param points Points the segment refers to
  /// @return -log10 of the number of false alarms
  inline FT eval(const EdgeSegment& seg, const PointVector& points) const {
    return range_ > 0
               ? log_nfaNT(static_cast<int>(seg.size()) - 1, aligned(matx_, seg, points, th_, range_), p_, logNT_)
               : log_nfaNT(static_cast<int>(seg.size()) - 1, aligned(matx_, maty_, seg, points, th_), p_, logNT_);
  }

  /// @brief Significance of a segment, from the alignment of its pixels with a reference direction.
  ///
  /// @param seg Segment to rate
  /// @param points Points the segment refers to
  /// @param dir Reference direction, in the units of the direction data (degrees for a gradient)
  /// @return -log10 of the number of false alarms
  inline FT eval(const EdgeSegment& seg, const PointVector& points, FT dir) const {
    return range_ > 0
               ? log_nfaNT(static_cast<int>(seg.size()), aligned(matx_, seg, points, dir, th_, range_), p_, logNT_)
               : log_nfaNT(static_cast<int>(seg.size()), aligned(matx_, maty_, seg, points, dir, th_), p_, logNT_);
  }

  /// @brief Significance of a segment, from the alignment of its pixels with the gradient direction of a line.
  ///
  /// @param seg Segment to rate
  /// @param points Points the segment refers to
  /// @param line Line whose gradient angle is the reference
  /// @return -log10 of the number of false alarms
  inline FT eval(const EdgeSegment& seg, const PointVector& points, const Line<FT>& line) const {
    return range_ > 0
               ? log_nfaNT(static_cast<int>(seg.size()),
                           aligned(matx_, seg, points, line.gradientAnglef() / 360 * range_, th_, range_), p_, logNT_)
               : log_nfaNT(static_cast<int>(seg.size()), aligned(matx_, maty_, seg, points, line.gradientAnglef(), th_),
                           p_, logNT_);
  }

  /// @brief Significance of each segment, from the alignment of neighboring pixels.
  ///
  /// @param in Segments to rate
  /// @param points Points the segments refer to
  /// @param[out] n One value per segment, -log10 of the number of false alarms
  void eval(const EdgeSegmentVector& in, const PointVector& points, std::vector<FT>& n) const {
    n.clear();
    n.reserve(in.size());

    for_each(in.begin(), in.end(),
             [&points, &n, this](const EdgeSegment& seg) { n.push_back(this->eval(seg, points)); });
  }

  /// @brief Significance of each segment of a detector, from the alignment of neighboring pixels.
  ///
  /// @tparam MT Magnitude type of the detector
  /// @param in Detector with its segments and points
  /// @param[out] n One value per segment, -log10 of the number of false alarms
  template <class MT>
  inline void eval(const EsdBase<MT, PT>& in, std::vector<FT>& n) const {
    eval(in.segments(), in.points(), n);
  }

  /// @brief Significance of each segment, against one reference direction per segment.
  ///
  /// @param in Segments to rate
  /// @param points Points the segments refer to
  /// @param dir Reference direction of each segment, in the units of the direction data
  /// @param[out] n One value per segment, -log10 of the number of false alarms
  void eval(const EdgeSegmentVector& in,
            const PointVector& points,
            const std::vector<FT>& dir,
            std::vector<FT>& n) const {
    size_t s = in.size();
    n.clear();
    n.reserve(s);

    for (size_t i = 0; i != s; ++i) {
      n.push_back(eval(in[i], points, dir[i]));
    }
  }

  /// @brief Significance of each segment of a detector, against one reference direction per segment.
  ///
  /// @tparam MT Magnitude type of the detector
  /// @param in Detector with its segments and points
  /// @param dir Reference direction of each segment, in the units of the direction data
  /// @param[out] n One value per segment, -log10 of the number of false alarms
  template <class MT>
  inline void eval(const EsdBase<MT, PT>& in, const std::vector<FT>& dir, std::vector<FT>& n) const {
    eval(in.segments(), in.points(), dir, n);
  }

  /// @brief Significance of each segment, against the gradient direction of its line.
  ///
  /// @tparam LV Vector of lines
  /// @param in Segments to rate
  /// @param points Points the segments refer to
  /// @param line One line per segment
  /// @param[out] n One value per segment, -log10 of the number of false alarms
  template <class LV>
  void evalLV(const EdgeSegmentVector& in, const PointVector& points, const LV& line, std::vector<FT>& n) const {
    size_t s = in.size();
    n.clear();
    n.reserve(s);

    if (range_ > 0 && range_ != 360) {
      FT conv = range_ / 360;
      for (size_t i = 0; i != s; ++i) {
        n.push_back(eval(in[i], points, line[i].gradientAnglef() * conv));
      }
    } else {
      for (size_t i = 0; i != s; ++i) {
        n.push_back(eval(in[i], points, line[i].gradientAnglef()));
      }
    }
  }

  /// @brief Keep the significant parts of segments.
  ///
  /// A segment that is not significant is cut at its largest change of direction, and the parts are rated again.
  /// Parts keep only the reverse flag.
  ///
  /// @param in Segments to validate
  /// @param points Points the segments refer to
  /// @param[out] out Significant segments, as ranges of points
  /// @param[out] n One value per segment of out, -log10 of the number of false alarms
  void eval(const EdgeSegmentVector& in, const PointVector& points, EdgeSegmentVector& out, std::vector<FT>& n) const {
    std::vector<FT> dirVec;
    createDirVec(points, dirVec);
    eval(in, dirVec, out, n);
  }

  /// @brief Keep the significant parts of a detector's segments.
  ///
  /// @tparam MT Magnitude type of the detector
  /// @param in Detector with its segments and points
  /// @param[out] out Significant segments, as ranges of the detector's points
  /// @param[out] n One value per segment of out, -log10 of the number of false alarms
  template <class MT>
  inline void eval(const EsdBase<MT, PT>& in, EdgeSegmentVector& out, std::vector<FT>& n) const {
    eval(in.segments(), in.points(), out, n);
  }

  /// @brief Keep the significant parts of segments, with the point directions already looked up.
  ///
  /// A segment that is not significant is cut at its largest change of direction, and the parts are rated again.
  /// Parts keep only the reverse flag.
  ///
  /// @param in Segments to validate
  /// @param dirVec Direction of every point, as createDirVec() returns it
  /// @param[out] out Significant segments, as ranges of the points
  /// @param[out] n One value per segment of out, -log10 of the number of false alarms
  void eval(const EdgeSegmentVector& in,
            const std::vector<FT>& dirVec,
            EdgeSegmentVector& out,
            std::vector<FT>& n) const {
    out.clear();
    out.reserve(in.size());
    n.clear();
    n.reserve(in.size());

    for_each(in.begin(), in.end(), [&, this](const EdgeSegment& seg) { this->eval(seg, dirVec, out, n); });
  }

  /// @brief Look up the direction of every point.
  ///
  /// @param points Points in the image
  /// @param[out] dirVec Direction of each point, from the direction map or computed from the gradient
  void createDirVec(const PointVector& points, std::vector<FT>& dirVec) const {
    dirVec.clear();
    if (points.empty()) return;
    dirVec.reserve(points.size());

    if (range_ > 0) {
      for_each(points.begin(), points.end(),
               [&dirVec, this](const PT& p) { dirVec.push_back(get<FT>(this->matx_, p)); });
    } else {
      for_each(points.begin(), points.end(), [&dirVec, this](const PT& p) {
        dirVec.push_back(cv::fastAtan2(get<GT>(this->maty_, p), get<GT>(this->matx_, p)));
      });
    }
  }

  /// @brief Smaller angle between two directions given in radians.
  ///
  /// @param a First angle
  /// @param b Second angle
  /// @return Difference in [0, pi]
  inline static FT angleDiff(FT a, FT b) {
    static constexpr FT pi = static_cast<FT>(CV_PI);
    static constexpr FT pi2 = static_cast<FT>(CV_PI * 2);
    FT d = std::abs(a - b);
    if (d > pi2) d -= pi2 * static_cast<int>(d / pi2);
    return d > pi ? pi2 - d : d;
  }

  /// @brief Smaller angle between two directions given in degrees.
  ///
  /// @param a First angle
  /// @param b Second angle
  /// @return Difference in [0, 180]
  inline static FT angleDiffD(FT a, FT b) {
    FT d = std::abs(a - b);
    if (d > 360) d -= static_cast<FT>(360) * static_cast<FT>(static_cast<int>(d / 360));
    return d > 180 ? 360 - d : d;
  }

  /// @brief Smaller angle between two directions given in units of which r make a full circle.
  ///
  /// @param a First angle
  /// @param b Second angle
  /// @param r Full circle
  /// @return Difference in [0, r / 2]
  inline static FT angleDiff(FT a, FT b, FT r) {
    FT d = std::abs(a - b);
    if (d > r) d -= r * static_cast<FT>(static_cast<int>(d / r));
    return d > r / 2 ? r - d : d;
  }

  /// @brief Count the neighboring pixels of a segment that are aligned, with a direction map.
  ///
  /// @param dir Direction map of type FT
  /// @param seg Segment
  /// @param points Points the segment refers to
  /// @param th Angle threshold
  /// @param r Full circle
  /// @return Number of pixels whose direction differs by less than th from that of the pixel before
  inline static int aligned(const cv::Mat& dir, const EdgeSegment& seg, const PointVector& points, FT th, FT r) {
    int k = 0;
    size_t e = seg.end();
    FT last = get<FT>(dir, points[seg.begin()]);
    for (size_t i = seg.begin() + 1; i != e; ++i) {
      FT tmp = get<FT>(dir, points[i]);
      if (angleDiff(last, tmp, r) < th) ++k;
      last = tmp;
    }
    return k;
  }

  /// @brief Count the neighboring pixels of a segment that are aligned, with the directions of the points.
  ///
  /// @param dirVec Direction of every point
  /// @param seg Segment
  /// @param th Angle threshold
  /// @param r Full circle
  /// @return Number of pixels whose direction differs by less than th from that of the pixel before
  inline static int aligned(const std::vector<FT>& dirVec, const EdgeSegment& seg, FT th, FT r) {
    int k = 0;
    size_t e = seg.end();
    FT last = dirVec[seg.begin()];
    for (size_t i = seg.begin() + 1; i != e; ++i) {
      FT tmp = dirVec[i];
      if (angleDiff(last, tmp, r) < th) ++k;
      last = tmp;
    }
    return k;
  }

  /// @brief Count the neighboring pixels of a segment that are aligned, with a gradient; angles are in degrees.
  ///
  /// @param gx Gradient in x direction, type GT
  /// @param gy Gradient in y direction, type GT
  /// @param seg Segment
  /// @param points Points the segment refers to
  /// @param th Angle threshold in degrees
  /// @return Number of pixels whose direction differs by less than th from that of the pixel before
  inline static int aligned(
      const cv::Mat& gx, const cv::Mat& gy, const EdgeSegment& seg, const PointVector& points, FT th) {
    int k = 0;
    size_t e = seg.end();
    FT last = cv::fastAtan2(get<GT>(gy, points[seg.begin()]), get<GT>(gx, points[seg.begin()]));
    FT tmp;
    for (size_t i = seg.begin() + 1; i != e; ++i) {
      tmp = cv::fastAtan2(get<GT>(gy, points[i]), get<GT>(gx, points[i]));
      if (angleDiffD(last, tmp) < th) ++k;
      last = tmp;
    }
    return k;
  }

  /// @brief Count the pixels of a segment aligned with a reference direction, with a direction map.
  ///
  /// @param dMap Direction map of type FT
  /// @param seg Segment
  /// @param points Points the segment refers to
  /// @param dir Reference direction
  /// @param th Angle threshold
  /// @param r Full circle
  /// @return Number of pixels whose direction differs by less than th from dir
  inline static int aligned(
      const cv::Mat& dMap, const EdgeSegment& seg, const PointVector& points, FT dir, FT th, FT r) {
    int k = 0;
    size_t e = seg.end();
    for (size_t i = seg.begin(); i != e; ++i) {
      if (angleDiff(dir, get<FT>(dMap, points[i]), r) < th) ++k;
    }
    return k;
  }

  /// @brief Count the pixels of a segment aligned with a reference direction, with the directions of the points.
  ///
  /// @param dirVec Direction of every point
  /// @param seg Segment
  /// @param dir Reference direction
  /// @param th Angle threshold
  /// @param r Full circle
  /// @return Number of pixels whose direction differs by less than th from dir
  inline static int aligned(const std::vector<FT>& dirVec, EdgeSegment& seg, FT dir, FT th, FT r) {
    int k = 0;
    size_t e = seg.end();
    for (size_t i = seg.begin(); i != e; ++i) {
      if (angleDiff(dir, dirVec[i], r) < th) ++k;
    }
    return k;
  }

  /// @brief Count the pixels of a segment aligned with a reference direction, with a gradient; angles are in degrees.
  ///
  /// @param gx Gradient in x direction, type GT
  /// @param gy Gradient in y direction, type GT
  /// @param seg Segment
  /// @param points Points the segment refers to
  /// @param dir Reference direction in degrees
  /// @param th Angle threshold in degrees
  /// @return Number of pixels whose direction differs by less than th from dir
  inline static int aligned(
      const cv::Mat& gx, const cv::Mat& gy, const EdgeSegment& seg, const PointVector& points, FT dir, FT th) {
    int k = 0;
    size_t e = seg.end();
    for (size_t i = seg.begin(); i != e; ++i) {
      PT p = points[i];
      if (angleDiffD(dir, cv::fastAtan2(get<GT>(gy, p), get<GT>(gx, p))) < th) ++k;
    };
    return k;
  }

  /// @brief Compare floats by relative error.
  ///
  /// The resulting rounding error after floating point computations
  /// depend on the specific operations done. The same number computed by
  /// different algorithms could present different rounding errors. For a
  /// useful comparison, an estimation of the relative rounding error
  /// should be considered and compared to a factor times EPS. The factor
  /// should be related to the accumulated rounding error in the chain of
  /// computation. Here, as a simplification, a fixed factor is used.
  ///
  /// @param a First value
  /// @param b Second value
  /// @return Non-zero if the values are equal within 100 times the machine epsilon, relative to the larger one
  static int equal(FT a, FT b) {
    FT abs_diff, aa, bb, abs_max;
    /* trivial case */
    if (a == b) return true;
    abs_diff = std::abs(a - b);
    aa = std::abs(a);
    bb = std::abs(b);
    abs_max = aa > bb ? aa : bb;
    /* DBL_MIN is the smallest normalized number, thus, the smallest
    number whose relative error is bounded by DBL_EPSILON. For
    smaller numbers, the same quantization steps as for DBL_MIN
    are used. Then, for smaller numbers, a meaningful "relative"
    error should be computed by dividing the difference by DBL_MIN. */
    if (abs_max < std::numeric_limits<FT>::min()) abs_max = std::numeric_limits<FT>::min();
    /* equal if relative error <= factor x eps */
    return (abs_diff / abs_max) <= (RELATIVE_ERROR_FACTOR_NFA * std::numeric_limits<FT>::epsilon());
  }

  /// @brief Computes -log10(NFA).
  ///
  /// NFA stands for Number of False Alarms:
  /// @f[
  /// \mathrm{NFA} = NT \cdot B(n,k,p)
  /// @f]
  /// - NT       - number of tests
  /// - B(n,k,p) - tail of binomial distribution with parameters n,k and p:
  /// @f[
  /// B(n,k,p) = \sum_{j=k}^n
  /// \left(\begin{array}{c}n\\j\end{array}\right)
  /// p^{j} (1-p)^{n-j}
  /// @f]
  /// The value -log10(NFA) is equivalent but more intuitive than NFA:
  /// - -1 corresponds to 10 mean false alarms
  /// -  0 corresponds to 1 mean false alarm
  /// -  1 corresponds to 0.1 mean false alarms
  /// -  2 corresponds to 0.01 mean false alarms
  /// -  ...
  /// Used this way, the bigger the value, better the detection,
  /// and a logarithmic scale is used.
  ///
  /// The computation is based in the gamma function by the following
  /// relation:
  /// @f[
  /// \left(\begin{array}{c}n\\k\end{array}\right)
  /// = \frac{ \Gamma(n+1) }{ \Gamma(k+1) \cdot \Gamma(n-k+1) }.
  /// @f]
  /// We use efficient algorithms to compute the logarithm of
  /// the gamma function.
  /// To make the computation faster, not all the sum is computed, part
  /// of the terms are neglected based on a bound to the error obtained
  /// (an error of 10% in the result is accepted).
  ///
  /// @param n Number of trials of the binomial distribution.
  /// @param k Number of successes.
  /// @param p Probability of a success.
  /// @param logNT logarithm of Number of Tests
  /// @return -log10 of the number of false alarms
  /// @throws cv::Exception If n or k is negative, k exceeds n, or p is not between 0 and 1.
  static FT log_nfaNT(int n, int k, FT p, FT logNT) {
    FT tolerance = static_cast<FT>(0.1); /* an error of 10% in the result is accepted */
    FT log1term, term, bin_term, mult_term, bin_tail, err, p_term;
    int i;

    /* check parameters */
    CV_Assert(!(n < 0 || k < 0 || k > n || p <= 0.0 || p >= 1));

    /* trivial cases */
    if (n == 0 || k == 0) return -logNT;
    if (n == k) return -logNT - static_cast<FT>(n) * std::log10(p);

    /* probability term */
    p_term = p / (1 - p);

    /* compute the first term of the series */
    /*
    binomial_tail(n,k,p) = sum_{i=k}^n bincoef(n,i) * p^i * (1-p)^{n-i}
    where bincoef(n,i) are the binomial coefficients.
    But
    bincoef(n,k) = gamma(n+1) / ( gamma(k+1) * gamma(n-k+1) ).
    We use this to compute the first term. Actually the log of it.
    */
    log1term = log_gamma(static_cast<FT>(n + 1)) - log_gamma(static_cast<FT>(k + 1)) -
               log_gamma(static_cast<FT>(n - k + 1)) + static_cast<FT>(k) * std::log(p) +
               static_cast<FT>(n - k) * std::log(1 - p);
    term = std::exp(log1term);

    /* in some cases no more computations are needed */
    if (equal(term, 0)) {                              /* the first term is almost zero */
      if (static_cast<FT>(k) > static_cast<FT>(n) * p) /* at begin or end of the tail?  */
        return -log1term / MY_LN10 - logNT;            /* end: use just the first term  */
      else
        return -logNT; /* begin: the tail is roughly 1  */
    }

    /* compute more terms if needed */
    bin_tail = term;
    for (i = k + 1; i <= n; i++) {
      /*    As
      term_i = bincoef(n,i) * p^i * (1-p)^(n-i)
      and
      bincoef(n,i)/bincoef(n,i-1) = n-i+1 / i,
      then,
      term_i / term_i-1 = (n-i+1)/i * p/(1-p)
      and
      term_i = term_i-1 * (n-i+1)/i * p/(1-p).
      p/(1-p) is computed only once and stored in 'p_term'.
      */
      bin_term = static_cast<FT>(n - i + 1) / static_cast<FT>(i);
      mult_term = bin_term * p_term;
      term *= mult_term;
      bin_tail += term;
      if (bin_term < 1) {
        /* When bin_term<1 then mult_term_j<mult_term_i for j>i.
        Then, the error on the binomial tail when truncated at
        the i term can be bounded by a geometric series of form
        term_i * sum mult_term_i^j.                            */
        err = term * ((1 - std::pow(mult_term, static_cast<FT>(n - i + 1))) / (1 - mult_term) - 1);
        /* One wants an error at most of tolerance*final_result, or:
        tolerance * abs(-log10(bin_tail)-logNT).
        Now, the error that can be accepted on bin_tail is
        given by tolerance*final_result divided by the derivative
        of -log10(x) when x=bin_tail. that is:
        tolerance * abs(-log10(bin_tail)-logNT) / (1/bin_tail)
        Finally, we truncate the tail if the error is less than:
        tolerance * abs(-log10(bin_tail)-logNT) * bin_tail        */
        if (err < tolerance * std::abs(-std::log10(bin_tail) - logNT) * bin_tail) break;
      }
    }
    return -std::log10(bin_tail) - logNT;
  }

  /// @brief Same as log_nfaNT(), with the number of tests itself.
  ///
  /// @param n Number of trials
  /// @param k Number of successes
  /// @param p Probability of a success
  /// @param N Number of tests
  /// @return -log10 of the number of false alarms
  static inline FT log_nfa(int n, int k, FT p, int N) { return log_nfaNT(n, k, p, std::log10(static_cast<FT>(N))); }

  /// @brief Number of false alarms, 10 to the power of -log_nfa().
  ///
  /// @param n Number of trials
  /// @param k Number of successes
  /// @param p Probability of a success
  /// @param N Number of tests
  /// @return Number of false alarms
  static inline FT nfa(int n, int k, FT p, int N) { return std::pow(static_cast<FT>(10), -log_nfa(n, k, p, N)); }
};

/// @brief NFA validation using a binomial test whose tail is summed in full.
/// Like NfaBinom, with the same number of tests, the square of the number of pixels, but it computes every term of
/// the binomial tail in double precision instead of approximating and truncating it.
/// @tparam GT Gradient element type
/// @tparam FT Floating-point type
/// @tparam PT Point type
template <class GT, class FT, class PT>
class NfaBinom2 : public ValueManager {
  cv::Mat matx_, maty_;
  FT range_, log_e_, th_, p_;
  double N_;

  /// @brief Get the square of the number of pixels, which an int does not hold above 215 x 215 pixels.
  /// @param m Matrix of the size of the image
  /// @return Number of tests
  static double numberOfTests(const cv::Mat& m) {
    const double pixels = static_cast<double>(m.cols) * m.rows;
    return pixels * pixels;
  }

  void eval(const EdgeSegment& seg, const std::vector<FT>& dirVec, EdgeSegmentVector& v, std::vector<FT>& n) const {
    int l = static_cast<int>(seg.size() - 1);
    if (l < 1) return;
    // too short to be accepted even with every step aligned, and so is each part of it
    if (!(log_nfa(l, l, p_, N_) > log_e_)) return;
    int k;
    size_t pos;

    FT r = range_ > 0 ? range_ : 360;
    max_dist(seg, dirVec, r, pos, k);

    FT vnfa = log_nfa(l, k, p_, N_);
    if (vnfa > log_e_) {
      v.push_back(seg);
      n.push_back(vnfa);
      return;
    }

    if (pos <= seg.begin() + 1) {
      if (pos + 1 < seg.end() - 1) eval(EdgeSegment(pos + 1, seg.end(), seg.flags() & ES_REVERSE), dirVec, v, n);
    } else if (pos >= seg.end() - 2) {
      if (pos - 1 > seg.begin()) eval(EdgeSegment(seg.begin(), pos, seg.flags() & ES_REVERSE), dirVec, v, n);
    } else {
      if (pos - 1 > seg.begin()) eval(EdgeSegment(seg.begin(), pos, seg.flags() & ES_REVERSE), dirVec, v, n);
      if (pos + 1 < seg.end() - 1) eval(EdgeSegment(pos + 1, seg.end(), seg.flags() & ES_REVERSE), dirVec, v, n);
    }
  }

  inline void max_dist(const EdgeSegment& seg, const std::vector<FT>& dirVec, FT r, size_t& pos, int& k) const {
    pos = seg.begin();
    FT m = 0;
    k = 0;
    size_t e = seg.end();
    FT last = dirVec[pos], tmp, ad;
    for (size_t i = seg.begin() + 1; i != e; ++i) {
      tmp = dirVec[i];
      ad = NfaBinom<GT, FT, PT>::angleDiff(last, tmp, r);
      if (ad < th_) ++k;
      if (ad > m) {
        pos = i;
        m = ad;
      }
      last = tmp;
    }
  }

  void init() {
    this->add("nfa_log_e", std::bind(&NfaBinom2<GT, FT, PT>::valueLogEps, this, std::placeholders::_1),
              "Epsilon -log10(e).");
    this->add("nfa_precision", std::bind(&NfaBinom2<GT, FT, PT>::valuePrecision, this, std::placeholders::_1),
              "Precision for nfa.");
  }


 public:
  /// @brief Vector of points.
  typedef std::vector<PT> PointVector;

  /// @brief Construct a validator without direction data.
  ///
  /// @param log_e Significance threshold, -log10 of epsilon
  /// @param p Share of the angle range within which two directions count as aligned
  NfaBinom2(FT log_e = 0, FT p = static_cast<FT>(1.0 / 8))
      : matx_(), maty_(), range_(0), log_e_(log_e), th_(0), p_(p), N_(0) {
    init();
  }

  /// @brief Construct with the default settings, then apply named parameter values.
  ///
  /// @param options Parameter names and values to set
  NfaBinom2(const ValueManager::NameValueVector& options)
      : matx_(), maty_(), range_(0), log_e_(0), th_(0), p_(static_cast<FT>(1.0 / 8)), N_(0) {
    init();
    this->value(options);
  }

  /// @brief Construct with the default settings, then apply named parameter values.
  ///
  /// @param options Parameter names and values to set
  NfaBinom2(ValueManager::InitializerList options)
      : matx_(), maty_(), range_(0), log_e_(0), th_(0), p_(static_cast<FT>(1.0 / 8)), N_(0) {
    init();
    this->value(options);
  }

  /// @brief Construct a validator for a direction map.
  ///
  /// @param dir Direction angle per pixel, type FT; the data is shared, not copied
  /// @param r Full circle in the units of dir, such as 360
  /// @param log_e Significance threshold, -log10 of epsilon
  /// @param p Share of the angle range within which two directions count as aligned
  NfaBinom2(const cv::Mat& dir, FT r, FT log_e = 0, FT p = static_cast<FT>(1.0 / 8))
      : matx_(dir), maty_(), range_(r), log_e_(log_e), th_(0), p_(p), N_(0) {
    init();
    update(dir, r);
  }

  /// @brief Construct a validator for a gradient; directions are computed from it in degrees.
  ///
  /// @param gx Gradient in x direction, type GT; the data is shared, not copied
  /// @param gy Gradient in y direction, type GT; the data is shared, not copied
  /// @param log_e Significance threshold, -log10 of epsilon
  /// @param p Share of the angle range within which two directions count as aligned
  NfaBinom2(const cv::Mat& gx, const cv::Mat& gy, FT log_e = 0, FT p = static_cast<FT>(1.0 / 8))
      : matx_(gx), maty_(gy), range_(0), log_e_(log_e), th_(0), p_(p), N_(0) {
    init();
    update(gx, gy);
  }

  /// @brief Get or set the significance threshold via value interface.
  ///
  /// @param e Value object with the new value; Value::NAV() only reads
  /// @return The threshold, -log10 of epsilon, after the change if one was made
  Value valueLogEps(const Value& e = Value::NAV()) {
    if (e.type()) log_eps(e.get<FT>());
    return log_e_;
  }

  /// @brief Get the significance threshold.
  ///
  /// @return -log10 of epsilon; a segment has to exceed it to be accepted
  FT log_eps() const { return log_e_; }

  /// @brief Set the significance threshold.
  ///
  /// @param log_e -log10 of epsilon
  void log_eps(FT log_e) { log_e_ = log_e; }

  /// @brief Get epsilon, the number of false alarms a segment has to stay below.
  ///
  /// @return 10 to the power of -log_eps()
  FT epsilon() const { return std::pow(static_cast<FT>(10), -log_e_); }

  /// @brief Set epsilon.
  ///
  /// @param e Number of false alarms a segment has to stay below, more than 0
  void epsilon(FT e) { log_e_ = -std::log10(e); }

  /// @brief Get or set the precision via value interface.
  ///
  /// @param p Value object with the new value; Value::NAV() only reads
  /// @return The precision, after the change if one was made
  Value valuePrecision(const Value& p = Value::NAV()) {
    if (p.type()) precision(p.get<FT>());
    return p_;
  }

  /// @brief Get the precision.
  ///
  /// @return Share of the angle range within which two directions count as aligned
  FT precision() const { return p_; }

  /// @brief Set the precision and the angle threshold that follows from it.
  ///
  /// @param p Share of the angle range, more than 0 and less than 1
  void precision(FT p) {
    p_ = p;
    th_ = range_ > 0 ? range_ * p : 360 * p;
  }

  /// @brief Get the angle threshold.
  ///
  /// @return precision() times the full circle, in the units of the direction data
  FT threshold() const { return th_; }

  /// @brief Take a new direction map and compute the number of tests from its size.
  ///
  /// @param dir Direction angle per pixel, type FT; the data is shared, not copied
  /// @param range Full circle in the units of dir
  void update(const cv::Mat& dir, FT range) {
    matx_ = dir;
    range_ = range;
    N_ = numberOfTests(dir);
    th_ = range * p_;
  }

  /// @brief Take a new gradient and compute the number of tests from its size.
  ///
  /// @param gx Gradient in x direction, type GT; the data is shared, not copied
  /// @param gy Gradient in y direction, type GT; the data is shared, not copied
  void update(const cv::Mat& gx, const cv::Mat& gy) {
    matx_ = gx;
    maty_ = gy;
    range_ = 0;
    N_ = numberOfTests(gx);
    th_ = 360 * p_;
  }

  /// @brief Take the x and y gradient of a gradient filter.
  ///
  /// @tparam GRAD Gradient type with gx() and gy()
  /// @param grad Processed gradient
  template <class GRAD>
  void update(const GRAD& grad) {
    update(grad.gx(), grad.gy());
  }

  /// @brief Take the x and y gradient of an edge source.
  ///
  /// @param esource Processed edge source
  void update(EdgeSourceI& esource) { update(esource.gx(), esource.gy()); }


  /// @brief Significance of a segment, from the alignment of each pixel's direction with the previous one.
  ///
  /// @param seg Segment to rate
  /// @param points Points the segment refers to
  /// @return -log10 of the number of false alarms
  inline FT eval(const EdgeSegment& seg, const PointVector& points) const {
    return range_ > 0 ? log_nfa(static_cast<int>(seg.size()) - 1,
                                NfaBinom<GT, FT, PT>::aligned(matx_, seg, points, th_, range_), p_, N_)
                      : log_nfa(static_cast<int>(seg.size()) - 1,
                                NfaBinom<GT, FT, PT>::aligned(matx_, maty_, seg, points, th_), p_, N_);
  }

  /// @brief Significance of a segment, from the alignment of its pixels with a reference direction.
  ///
  /// @param seg Segment to rate
  /// @param points Points the segment refers to
  /// @param dir Reference direction, in the units of the direction data (degrees for a gradient)
  /// @return -log10 of the number of false alarms
  inline FT eval(const EdgeSegment& seg, const PointVector& points, FT dir) const {
    return range_ > 0 ? log_nfa(static_cast<int>(seg.size()),
                                NfaBinom<GT, FT, PT>::aligned(matx_, seg, points, dir, th_, range_), p_, N_)
                      : log_nfa(static_cast<int>(seg.size()),
                                NfaBinom<GT, FT, PT>::aligned(matx_, maty_, seg, points, dir, th_), p_, N_);
  }

  /// @brief Significance of a segment, from the alignment of its pixels with the gradient direction of a line.
  ///
  /// @param seg Segment to rate
  /// @param points Points the segment refers to
  /// @param line Line whose gradient angle is the reference
  /// @return -log10 of the number of false alarms
  inline FT eval(const EdgeSegment& seg, const PointVector& points, const Line<FT>& line) const {
    return range_ > 0
               ? log_nfa(static_cast<int>(seg.size()),
                         NfaBinom<GT, FT, PT>::aligned(matx_, seg, points, line.gradientAnglef() / 360 * range_, th_,
                                                       range_),
                         p_, N_)
               : log_nfa(static_cast<int>(seg.size()),
                         NfaBinom<GT, FT, PT>::aligned(matx_, maty_, seg, points, line.gradientAnglef(), th_), p_, N_);
  }

  /// @brief Significance of each segment, from the alignment of neighboring pixels.
  ///
  /// @param in Segments to rate
  /// @param points Points the segments refer to
  /// @param[out] n One value per segment, -log10 of the number of false alarms
  void eval(const EdgeSegmentVector& in, const PointVector& points, std::vector<FT>& n) const {
    n.clear();
    n.reserve(in.size());

    for_each(in.begin(), in.end(),
             [&points, &n, this](const EdgeSegment& seg) { n.push_back(this->eval(seg, points)); });
  }

  /// @brief Significance of each segment of a detector, from the alignment of neighboring pixels.
  ///
  /// @tparam MT Magnitude type of the detector
  /// @param in Detector with its segments and points
  /// @param[out] n One value per segment, -log10 of the number of false alarms
  template <class MT>
  inline void eval(const EsdBase<MT, PT>& in, std::vector<FT>& n) const {
    eval(in.segments(), in.points(), n);
  }

  /// @brief Significance of each segment, against one reference direction per segment.
  ///
  /// @param in Segments to rate
  /// @param points Points the segments refer to
  /// @param dir Reference direction of each segment, in the units of the direction data
  /// @param[out] n One value per segment, -log10 of the number of false alarms
  void eval(const EdgeSegmentVector& in,
            const PointVector& points,
            const std::vector<FT>& dir,
            std::vector<FT>& n) const {
    size_t s = in.size();
    n.clear();
    n.reserve(s);

    for (size_t i = 0; i != s; ++i) {
      n.push_back(eval(in[i], points, dir[i]));
    }
  }

  /// @brief Significance of each segment of a detector, against one reference direction per segment.
  ///
  /// @tparam MT Magnitude type of the detector
  /// @param in Detector with its segments and points
  /// @param dir Reference direction of each segment, in the units of the direction data
  /// @param[out] n One value per segment, -log10 of the number of false alarms
  template <class MT>
  inline void eval(const EsdBase<MT, PT>& in, const std::vector<FT>& dir, std::vector<FT>& n) const {
    eval(in.segments(), in.points(), dir, n);
  }

  /// @brief Significance of each segment, against the gradient direction of its line.
  ///
  /// @tparam LV Vector of lines
  /// @param in Segments to rate
  /// @param points Points the segments refer to
  /// @param line One line per segment
  /// @param[out] n One value per segment, -log10 of the number of false alarms
  template <class LV>
  void evalLV(const EdgeSegmentVector& in, const PointVector& points, const LV& line, std::vector<FT>& n) const {
    size_t s = in.size();
    n.clear();
    n.reserve(s);

    if (range_ > 0 && range_ != 360) {
      FT conv = range_ / 360;
      for (size_t i = 0; i != s; ++i) {
        n.push_back(eval(in[i], points, line[i].gradientAnglef() * conv));
      }
    } else {
      for (size_t i = 0; i != s; ++i) {
        n.push_back(eval(in[i], points, line[i].gradientAnglef()));
      }
    }
  }

  /// @brief Keep the significant parts of segments.
  ///
  /// A segment that is not significant is cut at its largest change of direction, and the parts are rated again.
  /// Parts keep only the reverse flag.
  ///
  /// @param in Segments to validate
  /// @param points Points the segments refer to
  /// @param[out] out Significant segments, as ranges of points
  /// @param[out] n One value per segment of out, -log10 of the number of false alarms
  void eval(const EdgeSegmentVector& in, const PointVector& points, EdgeSegmentVector& out, std::vector<FT>& n) const {
    std::vector<FT> dirVec;
    createDirVec(points, dirVec);
    eval(in, dirVec, out, n);
  }

  /// @brief Keep the significant parts of a detector's segments.
  ///
  /// @tparam MT Magnitude type of the detector
  /// @param in Detector with its segments and points
  /// @param[out] out Significant segments, as ranges of the detector's points
  /// @param[out] n One value per segment of out, -log10 of the number of false alarms
  template <class MT>
  inline void eval(const EsdBase<MT, PT>& in, EdgeSegmentVector& out, std::vector<FT>& n) const {
    eval(in.segments(), in.points(), out, n);
  }

  /// @brief Keep the significant parts of segments, with the point directions already looked up.
  ///
  /// A segment that is not significant is cut at its largest change of direction, and the parts are rated again.
  /// Parts keep only the reverse flag.
  ///
  /// @param in Segments to validate
  /// @param dirVec Direction of every point, as createDirVec() returns it
  /// @param[out] out Significant segments, as ranges of the points
  /// @param[out] n One value per segment of out, -log10 of the number of false alarms
  void eval(const EdgeSegmentVector& in,
            const std::vector<FT>& dirVec,
            EdgeSegmentVector& out,
            std::vector<FT>& n) const {
    out.clear();
    out.reserve(in.size());
    n.clear();
    n.reserve(in.size());

    for_each(in.begin(), in.end(), [&, this](const EdgeSegment& seg) { this->eval(seg, dirVec, out, n); });
  }

  /// @brief Look up the direction of every point.
  ///
  /// @param points Points in the image
  /// @param[out] dirVec Direction of each point, from the direction map or computed from the gradient
  void createDirVec(const PointVector& points, std::vector<FT>& dirVec) const {
    dirVec.clear();
    if (points.empty()) return;
    dirVec.reserve(points.size());

    if (range_ > 0) {
      for_each(points.begin(), points.end(),
               [&dirVec, this](const PT& p) { dirVec.push_back(get<FT>(this->matx_, p)); });
    } else {
      for_each(points.begin(), points.end(), [&dirVec, this](const PT& p) {
        dirVec.push_back(cv::fastAtan2(get<GT>(this->maty_, p), get<GT>(this->matx_, p)));
      });
    }
  }

  /// @brief Number of false alarms: N times the probability of at least k successes in n tries.
  /// @param n Number of tries
  /// @param k Number of successes
  /// @param p Probability of one success
  /// @param N Number of tests
  /// @return Number of false alarms
  static FT nfa(int n, int k, FT p, double N) { return static_cast<FT>(N * binomialTail(n, k, p)); }

  /// @brief Significance -log10(nfa) of k successes in n tries.
  /// @param n Number of tries
  /// @param k Number of successes
  /// @param p Probability of one success
  /// @param N Number of tests
  /// @return Significance; more than 0 for less than one false alarm
  static FT log_nfa(int n, int k, FT p, double N) {
    return static_cast<FT>(-(std::log10(N) + std::log10(binomialTail(n, k, p))));
  }

 private:
  /// @brief Get the probability of at least k successes in n tries.
  /// The terms are built from logarithms, because the binomial coefficients overflow for the lengths of segments.
  /// @param n Number of tries
  /// @param k Number of successes
  /// @param p Probability of one success
  /// @return Probability
  static double binomialTail(int n, int k, FT p) {
    CV_Assert(!(n < 0 || k < 0 || k > n || p <= 0 || p >= 1));
    if (k == 0) return 1;

    const double log_p = std::log(static_cast<double>(p));
    const double log_q = std::log1p(-static_cast<double>(p));
    double sum = 0;
    for (int i = k; i <= n; ++i) {
      sum += std::exp(std::lgamma(n + 1.0) - std::lgamma(i + 1.0) - std::lgamma(n - i + 1.0) + i * log_p +
                      (n - i) * log_q);
    }
    return sum;
  }
};


}  // namespace lsfm
