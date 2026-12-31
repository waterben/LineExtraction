# Ground truth inspector

<!-- help:include ../../../../resources/help/inspector.md -->

## Match

1. Load ground truth and detect.
2. Choose the checks and press **Match**.
3. Click a truth line in the list or in the image: its matching lines are drawn
   wider and listed with their errors. A truth line with an empty list was missed.
   `highlighted only` hides everything else.
4. With a truth line chosen, select any line: the values of the pair are stated,
   the distances signed.

The counts that pair each line once are [the scores](scores.md).

## Compare before and after

1. Tick `compare with before a change`.
2. Change the lines, for example with
   [Optimize position](optimize-position.md).
3. The matches of before and after stand one above the other. Where both have as
   many matches, `gain %` states how much each error fell.

**Save LaTeX** writes the tables to `analysis.txt`.
