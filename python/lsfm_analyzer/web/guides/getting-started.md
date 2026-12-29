# Getting started

The Line Analyzer detects line segments in an image, lets you tune the detector,
change and inspect single lines and measure the result against ground truth.

## Detect lines

1. **Load an image.** Use the file button, drop a file onto the page or choose one
   under `example`. `easy` and `hard` are synthetic images that come with the
   ground truth of their lines.
2. The lines are detected at once. The status line counts them and states the
   time.
3. **Choose a detector** in the tab `Detect`. See [the detector](detector.md).
4. **Choose a preset**, `fast`, `balanced` or `accurate`, or change single
   parameters. Every change detects again.

## Look at the picture

- The wheel zooms about the pointer, dragging pans.
- `shown` draws the image or one of the detector's layers, such as the gradient
  magnitude. The pointer reads the position and value of a pixel.
- `arrows` draws [the gradient or the phase](arrows.md).
- `Display` chooses the colors, the line color, normals, marks and a grid, over
  the image or behind it.
  **Fit image** and **Zoom to line** move the view. None of this detects again.

## Inspect and change a line

Click a line in the image or in the table. Its [profile](line-profile.md) and
[quality surface](quality-surface.md) are shown below, and the tab `Lines`
[changes it](lines.md).

## A full pass

1. Load an image, detect, and try the presets.
2. In `Evaluate`, load ground truth and read [the scores](scores.md).
3. In `Lines`, run [Optimize position](optimize-position.md), then
   [Join broken lines](join-lines.md) and, for noisy results,
   [Filter by significance](significance.md).
4. Evaluate again. The [inspector](inspector.md) compares line by line what has
   changed.

To see several detectors side by side, or to search a detector's parameters,
use the tab [Compare](compare.md).
