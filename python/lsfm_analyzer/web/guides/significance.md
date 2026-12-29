# Filter by significance

Removes lines that noise would give as well. Each line gets the number of false
alarms (NFA): how many lines as good are expected in an image of pure noise. The
value used is `-log10(NFA)`, so higher is more significant.

| Value | Expected false alarms |
|-------|-----------------------|
| -1 | 10, very likely noise |
| 0 | 1, borderline |
| 1 | 0.1, significant |
| 2 | 0.01, very significant |

## What is measured

- `contrast`: the smallest gradient magnitude along the line. A line with one
  faint spot counts as faint.
- `orientation`: how many pixels along it have a gradient square to the line,
  within `tau` degrees.

A line's value depends on all the lines there are.

## Values

| Value | Default | Meaning |
|-------|---------|---------|
| `measure` | `contrast` | what a line is judged by |
| `mode` | `threshold` | keep lines at or above the threshold, or the `best` ones |
| `threshold` | 0 | with mode `threshold`: the least value kept |
| `count` | 50 | with mode `best`: how many lines are kept |
| `tau` | 22.5 | for `orientation`: how far a gradient may turn and still agree |
| `p` | 0.125 | the chance of agreeing by accident, `tau` / 180 |

## Steps

1. Detect, then optionally run [Optimize position](optimize-position.md) and
   [Join broken lines](join-lines.md).
2. Open this tool in the tab `Lines` and press **Run**.
3. Raise `threshold` to keep only the most significant lines, or choose `best`
   with a `count`. **Undo** takes a run back.
