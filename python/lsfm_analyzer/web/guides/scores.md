# Scores against ground truth

The scores measure the detected lines against ground truth, lines marked by hand
or drawn with the image.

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

## How lines are matched

Each line is paired with at most one truth line, the nearest pair first, where
the mean distance of their end points is at most the `match threshold`.

| Score | Meaning |
|-------|---------|
| precision | share of detected lines that have a partner |
| recall | share of truth lines that were found |
| F1 | the harmonic mean of the two |
| sAP | the mean F1 at 5, 10 and 15 pixels, whatever the threshold |

The counts are true positives, false positives (lines without a partner) and
false negatives (missed truth lines). For line by line errors use the
[inspector](inspector.md).
