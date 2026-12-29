# Comparing and searching

The tab `Compare` runs several detectors on the same image, and tries values of
one detector's parameters. Load ground truth in `Evaluate` first, to have scores.

## Compare detectors

1. Tick the detectors. `All` and `None` tick all or none.
2. Choose a `preset` for all of them, or `current values` to use what the session
   holds. `runs, the fastest counts` repeats each detection for a steadier time.
3. Press **Compare**. A row appears as each detector is done: lines, time, F1 of
   whole lines and of the covered length. The row's tooltip has precision and
   recall.
4. Tick a row to draw its lines over the image in a color of its own. **Use**
   chooses its detector and preset.

`F1` counts whole lines, `cov. F1` the length they cover. A line found in pieces
counts for the second and hardly for the first.

## Search parameters

1. Choose the detector in the tab `Detect`.
2. Tick the parameters to search and set `low`, `high` and `step`.
3. Set how to search, and what counts as best.
4. Press **Search**. The status states the best score so far. **Apply** sets the
   values of a result.

| Value | Meaning |
|-------|---------|
| `strategy` | `random` tries some configurations, `grid` every step of every range |
| `configurations, at random` | how many a random search tries |
| `seed, 0 for a new one` | the same seed gives the same random configurations |
| `best by` | F1, precision or recall |
| `measure` | pair whole lines by their end points, or count covered length |
| `match threshold (px)` | largest end point distance of a pair |

A search fits the settings to the images it scores on, here the one you see.

**Cancel** stops either job after the detection that runs.
See also [the scores](scores.md) and [the detector](detector.md).
