# Scores against ground truth


## Steps

1. Load the examples `easy` or `hard`, which bring their ground truth, or load your
   own image and then a ground truth file.
2. Detect.
3. Press **Evaluate**. The lines are colored by whether they have a partner.
4. Change the detector, a preset or run a tool, and evaluate again.

## Ground truth files

A CSV or text file with one line per segment, as `x1,y1,x2,y2`, or as
`image_name,x1,y1,x2,y2` for several images. Coordinates are pixels of the
prepared image. For normalized coordinates, tick the box before choosing the
file.

<!-- help:include ../../../../resources/help/scores.md -->

For line by line errors use the [inspector](inspector.md).
