---
summary: The gradient direction as an 8 bit image, without computing the direction first.
code:
  - libs/imgproc/include/imgproc/direction_display.hpp
  - python/lsfm_analyzer/session.py
thesis: new
reports:
  - direction-display
---
# Gradient direction for display

## Idea

Showing the direction layer of a detector means two passes over the image with `atan2` in
double and a mapping of the result to 8 bit, which together take about as long as the
detection. The screen needs one of 256 values per pixel, not the angle. A short polynomial
settles that value for all but the pixels whose angle lies next to the step between two
values, and only for those `atan2` is asked. The image is, pixel for pixel, the one the
slow way gives.

## How it works

1. A polynomial gives an angle within 2e-6 radians of `atan2` for every gradient pair
   (Abramowitz and Stegun, formula 4.4.49, after reducing the pair to the first eighth
   of the circle). It runs on eight pixels at once on an x86 processor with AVX2, else on
   four with OpenCV's universal intrinsics. Both give the same angles to the last bit.
2. The image's lowest and highest angle stand for 0 and 255, as in any displayed layer.
   The pixels within 4e-6 radians of the polynomial's lowest and highest get `atan2`, so
   that the range is exact.
3. Each pixel is mapped, 16 at a time in single precision. Where one of them lies within
   the margin of the step between two 8 bit values, these 16 are mapped in double
   precision, and `atan2` decides for the pixels next to a step.

The rows are shared between the threads of `cv::parallel_for_`.

## Limits

- It needs `int16` gradients, as the Sobel, Scharr and Prewitt operators give them for
  8 bit images. The analyzer uses it for the built-in detectors whose `dir` layer is
  `atan2` of their `gx` and `gy`; quadrature and phase congruency variants keep their
  own direction.
- It makes the picture only. A value read at a pixel and a profile still compute the
  float direction.

## Since the thesis

New. The thesis computes the direction as an image of its own and does not show it in a
browser.

## Sources

- M. Abramowitz and I. A. Stegun, *Handbook of Mathematical Functions*, 1964, formula
  4.4.49, the polynomial for the arctangent.
