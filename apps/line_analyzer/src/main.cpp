#include "3d_profile_plot.h"
#include "accuracypanel.h"
#include "analyzer.h"
#include "continuity_optimizer.h"
#include "ground_truth_inspector.h"
#include "helpers.h"
#include "nfa_filter.h"
#include "precision_optimizer.h"
#include "profile_analyzer.h"

#include <QApplication>
#include <QMessageBox>
#include <iostream>

/**
 * @brief Custom QApplication subclass that catches uncaught exceptions in
 *        Qt event handlers, preventing std::terminate from being called.
 *
 * Any exception escaping a slot/event handler is caught here, logged to
 * stderr, and shown to the user in a modal error dialog.
 */
class SafeApplication : public QApplication {
 public:
  using QApplication::QApplication;

  bool notify(QObject* receiver, QEvent* event) override {
    try {
      return QApplication::notify(receiver, event);
    } catch (const std::exception& ex) {
      std::cerr << "Uncaught exception: " << ex.what() << std::endl;
      QMessageBox::critical(nullptr, tr("Unexpected Error"), tr("An unexpected error occurred:\n%1").arg(ex.what()));
    } catch (...) {
      std::cerr << "Uncaught unknown exception" << std::endl;
      QMessageBox::critical(nullptr, tr("Unexpected Error"), tr("An unknown error occurred."));
    }
    return false;
  }
};

#include <edge/edge_drawing.hpp>
#include <edge/edge_simple.hpp>
#include <lsd/lsd_burns.hpp>
#include <lsd/lsd_cc.hpp>
#include <lsd/lsd_cp.hpp>
#include <lsd/lsd_edlz.hpp>
#include <lsd/lsd_el.hpp>
#include <lsd/lsd_el_susan.hpp>
#include <lsd/lsd_ep.hpp>
#include <lsd/lsd_fbw.hpp>
#include <lsd/lsd_fgioi.hpp>
#include <lsd/lsd_hcv.hpp>

#ifdef _MSC_VER
#  include <lsd/lsd_edta.hpp>
#  pragma comment(lib, "../../../lib/EDLinesLib.lib")  // DetectLinesByED function
#  if (_MSC_VER >= 1900)
#    pragma comment( \
        lib,         \
        "legacy_stdio_definitions.lib")  // add legacy_stdio_definitions.lib for VS2015 because of define changes!!!
#  endif
#endif

int main(int argc, char* argv[]) {
  SafeApplication a(argc, argv);
  Analyzer w;

  w.addDetector(createDetectorES<lsfm::LsdEL<float_type, cv::Point_>>("LSD EL", D_MAG_SQR));
  w.addDetector(
      createDetectorES<
          lsfm::LsdEL<float_type, cv::Point_, lsfm::Vec2i,
                      lsfm::EdgeSourceGRAD<lsfm::DerivativeGradient<uchar, short, int, float_type,
                                                                    lsfm::SobelDerivative, lsfm::QuadraticMagnitude>,
                                           lsfm::NonMaximaSuppression<short, int, float_type>>,
                      lsfm::EsdDrawing<int, lsfm::NonMaximaSuppression<short, int, float_type>::NUM_DIR>>>("LSD ED",
                                                                                                           D_MAG_SQR));
  w.addDetector(
      createDetectorES<
          lsfm::LsdEL<float_type, cv::Point_, lsfm::Vec2i,
                      lsfm::EdgeSourceGRAD<lsfm::DerivativeGradient<uchar, short, int, float_type,
                                                                    lsfm::SobelDerivative, lsfm::QuadraticMagnitude>,
                                           lsfm::NonMaximaSuppression<short, int, float_type>>,
                      lsfm::EsdSimple<int, lsfm::NonMaximaSuppression<short, int, float_type>::NUM_DIR>>>("LSD ES",
                                                                                                          D_MAG_SQR));
  w.addDetector(createDetectorESP<lsfm::LsdEP<float_type, cv::Point_>>("LSD EP", D_MAG_SQR));
  w.addDetector(createDetectorGS<lsfm::LsdCC<float_type, cv::Point_>>("LSD CC", D_MAG_SQR));
  w.addDetector(createDetectorGSP<lsfm::LsdCP<float_type, cv::Point_>>("LSD CP", D_MAG_SQR));

  w.addDetector(createDetectorE<lsfm::LsdHough<float_type, cv::Point_>>("LSD HOUGH", D_MAG_SQR));
  w.addDetector(createDetectorE<lsfm::LsdHoughP<float_type, cv::Point_>>("LSD HOUGHP", D_MAG_SQR));

  w.addDetector(createDetector<lsfm::LsdBurns<float_type, cv::Point_>>("LSD BURNS", D_MAG_SQR));
  w.addDetector(createDetectorND<lsfm::LsdFGioi<float_type, cv::Point_>>("LSD FGIOI"));
  w.addDetector(createDetector<lsfm::LsdFBW<float_type, cv::Point_>>("LSD FBW", D_MAG_SQR));
  w.addDetector(createDetector<lsfm::LsdEDLZ<float_type, cv::Point_>>("LSD EDLZ"));
#ifdef _MSC_VER
  w.addDetector(createDetectorND<lsfm::LsdEDTA<float_type, cv::Point_>>("LSD EDTA"));
#endif

  using El = lsfm::ElSusanVariants<float_type, cv::Point_, lsfm::Vec2i>;
  w.addDetector(createDetectorES<El::QfstOdd>("LSD EL QFSt Odd"));
  w.addDetector(createDetectorES<El::SqOdd>("LSD EL SQ Odd"));
  w.addDetector(createDetectorES<El::SqfOdd>("LSD EL SQF Odd"));
  w.addDetector(createDetectorES<El::SqlgfOdd>("LSD EL SQLGF Odd"));
  w.addDetector(createDetectorES<El::QfstEven>("LSD EL QFSt Even"));
  w.addDetector(createDetectorES<El::SqEven>("LSD EL SQ Even"));
  w.addDetector(createDetectorES<El::SqfEven>("LSD EL SQF Even"));
  w.addDetector(createDetectorES<El::SqlgfEven>("LSD EL SQLGF Even"));
  w.addDetector(createDetectorES<El::Pclg>("LSD EL PCLG"));
  w.addDetector(createDetectorES<El::Pcsq>("LSD EL PCSQ"));
  w.addDetector(createDetectorES<El::Pclsq>("LSD EL PCLSq"));
  w.addDetector(createDetectorES<El::Pclsqf>("LSD EL PCLSqf"));
  w.addDetector(createDetectorES<El::Susan>("LSD EL SUSAN"));
  w.addDetector(createDetectorES<El::Rmg>("LSD EL RMG"));
  w.addDetector(createDetectorES<El::Rcmg>("LSD EL RCMG", D_COLOR_INPUT));

  w.addTool<PrecisionOptimizer>();
  w.addTool<ContinuityOptimizer>();
  w.addTool<ProfileAnalyzer>();
  w.addTool<POFuncPlot>();
  w.addTool<AccuracyPanel>();
  w.addTool<NfaFilter>();
  w.addTool<LineAnalyser2D>();

  w.show();

  return a.exec();
}
