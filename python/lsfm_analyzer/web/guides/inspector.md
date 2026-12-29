# Ground truth inspector

The inspector shows which lines are wrong and why. Unlike [the scores](scores.md),
one truth line may have several matching lines, and one line may match several
truth lines.

## Match

1. Load ground truth and detect.
2. Choose the checks and press **Match**. A line matches a truth line when it
   passes every check that is ticked:

| Check | Default | Passes when |
|-------|---------|-------------|
| `distance` | 1.5 px | both end points lie that close to the infinite truth line |
| `angle` | 4 degrees | the orientations differ no more |
| `error` | 1.0 | the error value is that small |

The error value is the mean distance of the line to the infinite truth line.

3. Click a truth line in the list or in the image: its matching lines are drawn
   wider and listed with their errors. A truth line with an empty list was missed.
   `highlighted only` hides everything else.
4. With a truth line chosen, select any line: the values of the pair are stated,
   the distances signed.

## Compare before and after

1. Tick `compare with before a change`.
2. Change the lines, for example with
   [Optimize position](optimize-position.md).
3. The matches of before and after stand one above the other. Where both have as
   many matches, `gain %` states how much each error fell.

**Save LaTeX** writes the tables to `analysis.txt`.
