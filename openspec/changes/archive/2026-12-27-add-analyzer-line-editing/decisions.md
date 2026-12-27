# Decisions

## D-001 -- 2026-12-27 -- proposal Keep a pending move when another line is selected -- accepted

What: a move that is not kept yet is kept when another line is selected, as a step that Undo takes back.
Why: the Line Analyzer application leaves the moved line where it is, and dropping it would lose work without saying so. The other options were to drop it, or to ask.

Reviewed: 2026-12-27 -- accept all three, as proposed

## D-002 -- 2026-12-27 -- proposal A new detection drops the steps -- accepted

What: changed lines and their steps are dropped with a new detection, a changed parameter included, and the page says so beside the steps.
Why: a step names a line by its position, which means another line after a new detection. The other options were to run the steps again on the new lines, which is left for later, or to keep the old lines until Detect is pressed.

Reviewed: 2026-12-27 -- accept all three, as proposed

## D-003 -- 2026-12-27 -- 1.1 The ends of a line move from its first point towards its second -- accepted

What: a move's `start` and `end` are positive from the first end point towards the second, also for a line whose direction was flipped or whose end points were set the other way round.
Why: the Line Analyzer application moves the ends along the direction the normal gives, so after a flip the same slider value shortens where it lengthened before. Detected lines behave the same either way. The other option was to keep the application's behavior.

Reviewed: 2026-12-27 -- accept all three, as proposed
