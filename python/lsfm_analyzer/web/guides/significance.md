# Filter by significance

<!-- help:include ../../../../resources/help/significance.md -->

The measures are `contrast` and `orientation`, with `tau` as the angle tolerance.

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
