/// @file noise_test.cpp
/// @brief Noise addition.
///
/// Adds Gaussian noise with a sigma of 10 to 50 to an image and writes the
/// results to ./results/noise/.
///
/// @usage ./noise_test [image_path]
/// @param image_path Optional path to input image (default: circle.png)

#include <imgproc/image_operator.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/opencv.hpp>
#include <utility/test_images.hpp>

#include <ctime>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>


using namespace std;
using namespace lsfm;
using namespace cv;

int main(int argc, char** argv) {
  lsfm::TestImages::init(argv[0]);
  string filename = argc >= 2 ? argv[1] : lsfm::TestImages::circle();

  cv::Mat src = cv::imread(filename);
  if (src.empty()) {
    cout << "Can not open " << filename << endl;
    return 1;
  }

  const string path = "results/noise/";
  std::filesystem::create_directories(path);
  const string name = std::filesystem::path(filename).stem().string();

  cv::Mat noise = src.clone();
  GaussianNoiseOperator n10(10);
  n10.apply(noise);
  imwrite(path + name + "_noise10.png", noise);

  noise = src.clone();
  GaussianNoiseOperator n20(20);
  n20.apply(noise);
  imwrite(path + name + "_noise20.png", noise);

  noise = src.clone();
  GaussianNoiseOperator n30(30);
  n30.apply(noise);
  imwrite(path + name + "_noise30.png", noise);

  noise = src.clone();
  GaussianNoiseOperator n40(40);
  n40.apply(noise);
  imwrite(path + name + "_noise40.png", noise);

  noise = src.clone();
  GaussianNoiseOperator n50(50);
  n50.apply(noise);
  imwrite(path + name + "_noise50.png", noise);

  cout << "Noisy images written to " << std::filesystem::absolute(path).string() << endl;
  return 0;
}
