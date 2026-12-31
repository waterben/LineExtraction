## What it compares

The inspector shows which lines are wrong and why. Unlike the scores, which pair each line with one partner at most, one truth line may have several matching lines here, and one line may match several truth lines.

A line matches a truth line when it passes every check that is switched on:

| Check | Default | Passes when |
|-------|---------|-------------|
| distance | 1.5 px | both end points lie that close to the infinite truth line |
| angle | 4 degrees | the orientations differ no more, whichever way the two point |
| error | 1.0 | the error value is that small |

The error value is the mean distance of the line to the infinite truth line. A truth line without a match was missed.
