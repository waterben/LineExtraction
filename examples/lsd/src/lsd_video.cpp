/// @file lsd_video.cpp
/// @brief Real-time LSD on video streams.
///
/// Demonstrates real-time line segment detection on video:
/// - Webcam or video file input
/// - Frame-by-frame LSD processing
/// - Real-time visualization of detected lines
///
/// @usage ./lsd_video [video_path]
/// @param video_path Optional path to video file (default: webcam)

#include <geometry/draw.hpp>
#include <lsd/lsd_el.hpp>
#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <utility/show_image.hpp>
#include <utility/test_images.hpp>

#include <fstream>
#include <iostream>
#include <string>

using namespace std;
using namespace lsfm;


int main(int argc, char** argv) {
  TestImages::init(argv[0]);
  cv::VideoCapture capture;

  if (argc > 1)
    capture = cv::VideoCapture(argv[1]);
  else
    capture = cv::VideoCapture(0);

  cv::Mat frame;
  if (!capture.read(frame) || frame.empty()) {
    cout << "Can not read a frame of " << (argc > 1 ? argv[1] : "the camera") << endl
         << "usage: lsd_video [video_path], by default the first camera" << endl;
    return 1;
  }

  cv::Size size = frame.size();
  cout << "Image size: " << size.width << " x " << size.height << '\n' << endl;

  typedef float FT;
  typedef LsdEL<FT> LSD;

  // similar settings
  LSD lsd(0.01f, 0.02f, 20, 2, 10, 40, EL_USE_NFA);

  double start;
  double duration_ms;
  double cumulative_duration = 0;
  int count = 0;

  cout << "this frame \t average \t fps \t frame\t\t" << endl;

  int exit_key_press = 0;
  while (exit_key_press != 'q') {
    count++;

    cv::Mat src = frame.clone();
    if (src.channels() != 1) cv::cvtColor(src, src, cv::COLOR_RGB2GRAY);

    // Reduce noise with a kernel 3x3
    cv::blur(src, src, cv::Size(3, 3));

    start = double(cv::getTickCount());

    lsd.detect(src);

    // end time
    duration_ms = (double(cv::getTickCount()) - start) * 1000 / cv::getTickFrequency();

    cumulative_duration += duration_ms;
    cout << duration_ms << "ms \t" << double(cumulative_duration / count) << "ms \t~" << int(1 / duration_ms * 1000)
         << "fps \t" << count << "frame \r" << flush;

    cv::Mat out(cv::Mat::zeros(frame.size(), CV_8UC3));
    frame.copyTo(out);

    lines(out, lsd.lineSegments(), cv::Scalar(255, 0, 0));
    showImage("video", out);

    if (!capture.read(frame) || frame.empty()) break;

    exit_key_press = waitForKey(1);
  }

  cout << '\n' << endl;
  capture.release();
  return 0;
}
