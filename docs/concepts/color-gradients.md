---
summary: Edges from all color channels, also between two colors of the same brightness.
code:
  - libs/imgproc/include/imgproc/derivative.hpp
  - libs/imgproc/include/imgproc/rcmg.hpp
  - libs/imgproc/include/imgproc/morphological_gradient.hpp
thesis: changed
reports:
  - color-gradient
  - color-morphological-gradient
  - thesis-tables
not_measured: The color morphological gradient is scored against marked lines only as a variant of LsdEL.
---
# Color gradients

## Idea

A gray image loses the edge between two colors of the same brightness. A gradient over
all channels keeps it.

## How it works

**`ColorSobelDerivative`** takes the Sobel gradient of every channel, sums their outer
products (Di Zenzo) and returns the direction in which the color changes most, with the
root mean square of the changes along it. The channel with the strongest gradient gives
the sign. Where all channels are equal, it equals the gray Sobel, so thresholds apply
unchanged. It goes wherever the gray derivative goes, so `DerivativeGradient` and the detectors built on it can read color images.

**`RCMGradient`**, the Robust Color Morphological Gradient of Evans and Liu, takes the
largest color distance between two pixels of a window, after rejecting the pairs that
are farthest apart, which removes noise. Its direction comes from where the two pixels
lie.

## Limits

- About 4 times the time of a gray detection for `ColorSobelDerivative`, for almost no
  gain on photos.
- The color morphological gradient slows steeply with the window: 7 x 7 with rejection
  takes over a second for 512 x 512 pixels.
- The direction of the color morphological gradient has no sign, since no color comes
  before another. The sign of `ColorSobelDerivative` can flip with noise where two
  channels change in opposite directions by about the same amount.

## Since the thesis

`ColorSobelDerivative` is new. The color morphological gradient is written new from its
paper and under the MIT license like the rest.

## Sources

- The thesis, chapter 3, "Information of Color", and chapter 4, "RCMG Operator".
- S. Di Zenzo, "A note on the gradient of a multi-image", Computer Vision, Graphics, and
  Image Processing 33, 1986.
- A. N. Evans, X. U. Liu, "A morphological gradient approach to color edge detection",
  IEEE Transactions on Image Processing 15(6), 2006.
