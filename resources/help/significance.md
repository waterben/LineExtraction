## What it does

The filter removes lines that noise would give as well. Each line gets the number of false alarms (NFA): how many lines as good are expected in an image of pure noise. The value used is `-log10(NFA)`, so higher is more significant.

| Value | Expected false alarms |
|-------|-----------------------|
| -1 | 10, very likely noise |
| 0 | 1, borderline |
| 1 | 0.1, significant |
| 2 | 0.01, very significant |

## What is measured

- By contrast: the smallest gradient magnitude along the line. A line with one faint spot counts as faint, and its value also depends on the other lines, which set how many tries there were.
- By orientation: how many pixels along the line have a gradient square to it, within an angle tolerance.
