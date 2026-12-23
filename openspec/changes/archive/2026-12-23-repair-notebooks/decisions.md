# Decisions

## D-001 -- 2026-12-22 -- 2.3 The painted patterns of the rendered pair -- accepted
What: the stereo demo says that lines inside the brick and grass patterns get a wrong depth and that the reprojection error cannot show it; the renderer stays as it is and its fault goes into the backlog.
Why: the review found 18 of the 47 kept lines at a depth off by 10 % or more, because `render_textured` paints in image space. Fixing the renderer changes the `lsfm` package, which this change leaves alone. The other options were a comparison with the true depth in section 10, which adds a section to the notebook, or leaving out the ground, which removes only some of these lines.
Reviewed: 2026-12-23 -- Ben: "Accept all decisions."

## D-002 -- 2026-12-22 -- 2.3 The merge threshold on the rendered pair -- accepted
What: `MERGE_DIST_TH` stays at 2.0, and the text says that this merges nothing on the rendered pair and that 10 does.
Why: the review found the text promising a reduction that the run does not show. A higher default would also change the result for the Middlebury scenes, which cannot be run here.
Reviewed: 2026-12-23 -- Ben: "Accept all decisions."

## D-003 -- 2026-12-22 -- 2.2 The memory error of `LsdEDLZ` -- accepted
What: the error has no entry in the backlog, and tutorial 3 leaves `synthetic_simple.png` out of its benchmark without a remark.
Why: a separate pull request fixes the detector, so an entry here would be out of date as soon as that one merges. Once it has, the image can come back.
Reviewed: 2026-12-23 -- Ben: "Accept all decisions."
