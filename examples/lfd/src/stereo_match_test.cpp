/// @file stereo_match_test.cpp
/// @brief Stereo line matching with epipolar constraints.
///
/// Demonstrates stereo line matching using geometric constraints:
/// - StereoLineFilter for epipolar constraint filtering
/// - Significant reduction in matching candidates
/// - Visualization of filtered correspondence pairs
///
/// @usage ./stereo_match_test [left_image] [right_image]
/// @param left_image Optional path to left stereo image
/// @param right_image Optional path to right stereo image

#include <geometry/draw.hpp>
#include <lfd/StereoLineFilter.hpp>
#include <lsd/lsd_cc.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/opencv.hpp>
#include <utility/show_image.hpp>
#include <utility/test_images.hpp>

#include <ctime>
#include <fstream>
#include <iostream>
#include <list>
#include <string>


using namespace std;
using namespace lsfm;
using namespace cv;


int main(int argc, char** argv) {
  TestImages::init(argv[0]);

  // Get stereo pair - defaults to Adirondack scene from MDB dataset
  auto [filename1, filename2] = TestImages::stereoPair("Adirondack", "H");

  if (argc > 2) {
    filename1 = argv[1];
    filename2 = argv[2];
  }

  cv::Mat src1 = imread(filename1, IMREAD_GRAYSCALE);
  cv::Mat src2 = imread(filename2, IMREAD_GRAYSCALE);

  if (src1.empty() || src2.empty()) {
    cout << "Can not open the stereo images. Pass a left and a right image, or download the Middlebury images"
         << " with tools/scripts/setup_mdb_dataset.sh --resolution H" << endl;
    return 1;
  }

  GaussianBlur(src1, src1, Size(3, 3), 0.6);
  GaussianBlur(src2, src2, Size(3, 3), 0.6);

  typedef float MyType;

  LsdCC<MyType> lsd1(0.008f, 0.012f, 30, 0, 2);
  LsdCC<MyType> lsd2(0.008f, 0.012f, 30, 0, 2);

  lsd1.detect(src1);
  lsd2.detect(src2);

  std::vector<FeatureMatch<MyType>> matches, matches2;
  StereoLineFilter<MyType, LsdCC<MyType>::LineSegmentVector> slf(src1.cols);

  double start = double(getTickCount());
  slf.train(lsd1.lineSegments(), lsd2.lineSegments());
  // slf.create1D(lsd1.lineSegments().size(), lsd2.lineSegments().size(),matches);
  slf.create(lsd1.lineSegments().size(), lsd2.lineSegments().size(), matches2);
  double end = double(getTickCount());
  std::cout << "stereo line filter time: " << (end - start) * 1000 / getTickFrequency() << "ms" << std::endl;
  std::cout << "lines left: " << lsd1.lineSegments().size() << ", lines right: " << lsd2.lineSegments().size()
            << std::endl;
  // size_t num = matches.size();
  size_t num = matches2.size();

  std::cout << "reduced candidates from " << lsd1.lineSegments().size() * lsd2.lineSegments().size() << " to " << num
            << std::endl;

  for (size_t i = 0; i != matches2.size(); ++i) {
    showImage("Detected Lines Img1", drawLine(src1, lsd1.lineSegments()[static_cast<size_t>(matches2[i].queryIdx)]));
    showImage("Detected Lines Img2", drawLine(src2, lsd2.lineSegments()[static_cast<size_t>(matches2[i].matchIdx)]));
    if (waitForKey() % 256 == 'q') break;
  }

  return 0;
}
