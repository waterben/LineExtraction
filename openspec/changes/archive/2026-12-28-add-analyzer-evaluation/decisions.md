# Decisions

No person was available while the change was proposed and refined. Each entry
is the most conservative option taken instead of asking.

## D-001 -- 2026-12-28 -- proposal -- accepted
What: the moved matching compares orientations: the angle between two lines is at most 90 degrees, whatever their directions. The application's scores change with it where it refused such a pair.
Why: the inspector's angle test counts two nearly equal lines as almost 180 degrees apart where their angles have different signs near 0, and refused horizontal truth lines that lay under detections. The other option was to move it as it is and put the fix on the backlog.

Reviewed: 2026-12-28 -- fix it

## D-002 -- 2026-12-28 -- proposal -- accepted
What: schema `lean`, although the change puts behavior under characterization, which the project's rule would plan on `strict`.
Why: the request names the schema.

Reviewed: 2026-12-28 -- accept all six

## D-003 -- 2026-12-28 -- proposal -- accepted
What: ground truth cannot be edited, the `Easy` and `Hard` examples are not bundled, and `CoverageMeasure` is not shown.
Why: the inspector edits nothing, the example ground truth is not committed and fixtures in a wheel were not asked for, and neither tool of the application shows coverage.

Reviewed: 2026-12-28 -- accept all six

## D-004 -- 2026-12-28 -- proposal -- accepted
What: a ground truth file is refused whole on any bad line, a zero-length segment included, and past 32 MiB, 100,000 images, 1,000,000 segments or 20,000 per image. Evaluation refuses more than 20,000,000 pairs of lines, and matching more than 1,000,000 matches.
Why: client files are untrusted. The application skips bad CSV lines and bounds nothing, so a file it reads may be refused.

Reviewed: 2026-12-28 -- accept all six

## D-005 -- 2026-12-28 -- proposal -- accepted
What: the application keeps its two file loaders, and `load_csv` stays as it is. Only the matching and the conversion of normalized coordinates are shared.
Why: what "moves into the library" covers. A shared strict reader would change which files the application and the evaluation tools accept.

Reviewed: 2026-12-28 -- accept all six

## D-006 -- 2026-12-28 -- proposal -- accepted
What: ground truth stays when the image changes, and a file with several images waits for a name.
Why: what the application's code does, though its README also speaks of a match by file name.

Reviewed: 2026-12-28 -- accept all six

## D-007 -- 2026-12-28 -- 3.3 Compare two runs of matches -- accepted
What: the change in percent pairs an earlier and a later match by their row, as the inspector does. With equal counts and different matches it compares unrelated pairs, and a value can then be very large.
Why: it keeps what the application shows. The other option is to pair the matches by their truth line.

Reviewed: 2026-12-28 -- accept all six
