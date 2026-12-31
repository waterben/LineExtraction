## How lines are matched

The scores measure the detected lines against ground truth, lines marked by hand or drawn with the image. Each detected line is paired with at most one truth line, the nearest pair first. The distance of a pair is the mean distance of their end points, taken in the better of the two orders, and a pair counts where it is at most the match threshold.

| Score | Meaning |
|-------|---------|
| precision | share of detected lines that have a partner |
| recall | share of truth lines that were found |
| F1 | the harmonic mean of the two |
| sAP | the mean F1 at 5, 10 and 15 pixels, whatever the threshold |

The counts are true positives, false positives (lines without a partner) and false negatives (missed truth lines).
