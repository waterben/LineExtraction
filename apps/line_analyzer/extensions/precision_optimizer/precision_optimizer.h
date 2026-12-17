#pragma once

#include "analyzer.h"
#include "helpers.h"
#include "ui_precision_optimizer.h"
#include <geometry/line_optimizer.hpp>

namespace Ui {
class PrecisionOptimizer;
}

class PrecisionOptimizer : public LATool {
  Q_OBJECT
  Q_DISABLE_COPY(PrecisionOptimizer)
  typedef Analyzer::LineVector LineVector;
  typedef Analyzer::Line Line;

  Ui::PrecisionOptimizer* ui{nullptr};
  Analyzer* ctrl{nullptr};
  const ImageSources* sources{nullptr};
  LineVector* lines{nullptr};
  int lineSel = -1;

 public:
  explicit PrecisionOptimizer(QWidget* parent = nullptr);
  ~PrecisionOptimizer();

  void connectTools(Analyzer* w);

 public slots:
  void updateSources(const ImageSources& src);
  void updateMaxIter();
  void updateAutoRotation();

  void setLineSel(int sel);

  void optimizeLine();
  void optimizeAllLines();

 signals:
  void lineOptimized(int idx);
  void linesOptimized();

 private:
  /// @brief Recompute rotation range from current detector's gradient kernel size.
  void computeAutoRotation();

  /// @brief Solver settings from the dialog's stop criterion and iteration limit.
  /// @param verbose Print each solver iteration.
  /// @return The options for LineOptimizer.
  lsfm::LineOptimizerOptions optimizerOptions(bool verbose) const;

  template <class mat_type>
  inline void optimize(const cv::Mat& mag,
                       double d_lower,
                       double d_upper,
                       double r_lower,
                       double r_upper,
                       double mean_param,
                       double derivative_prec,
                       typename lsfm::MeanHelper<double, cv::Point_>::func_type mean_op,
                       const lsfm::LineOptimizerOptions& opts) {
    int idx = 0;
    for_each(lines->begin(), lines->end(), [&](Line& l) {
      std::cout << "line: " << idx++;
      float_type d = 0, a = 0;
      lsfm::LineOptimizer<mat_type>::optimize(mag, l.modSegment(), d, a, d_lower, d_upper, r_lower, r_upper, mean_param,
                                              derivative_prec, mean_op, opts);
      l.mod.angle += a;
      l.mod.distance += d;
    });
  }
};
