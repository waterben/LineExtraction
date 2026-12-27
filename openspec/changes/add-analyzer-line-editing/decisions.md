# Decisions

## D-001 -- 2026-12-27 -- proposal Keep a pending move when another line is selected -- open

What: a move that is not kept yet is kept when another line is selected, as a step that Undo takes back.
Why: the Line Analyzer application leaves the moved line where it is, and dropping it would lose work without saying so. The other options were to drop it, or to ask.

## D-002 -- 2026-12-27 -- proposal A new detection drops the steps -- open

What: changed lines and their steps are dropped with a new detection, a changed parameter included, and the page says so beside the steps.
Why: a step names a line by its position, which means another line after a new detection. The other options were to run the steps again on the new lines, which is left for later, or to keep the old lines until Detect is pressed.
