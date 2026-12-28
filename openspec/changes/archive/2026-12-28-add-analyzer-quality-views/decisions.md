# Decisions

No person was available while the change was proposed and refined. Each entry
is the most conservative option taken instead of asking.

## D-001 -- 2026-12-27 -- proposal -- accepted
What: the surface shows the exact mean of the linear Sobel magnitude of the prepared image, the optimizer's defaults; no other magnitude source and no fast mean, although the application's plot has the fast mean on.
Why: which quality the surface shows. A surface that differs from what `Optimize position` maximizes would mislead.

Reviewed: 2026-12-28 -- accept all seven

## D-002 -- 2026-12-27 -- proposal -- accepted
What: the best mark is the precision optimizer's result within the plotted ranges, not the highest sample of the grid.
Why: what "the best position" is; the request asks for the library's optimizer. A grid sample can be higher.

Reviewed: 2026-12-28 -- accept all seven

## D-003 -- 2026-12-27 -- proposal -- accepted
What: arrows are the `Gx and Gy` mode alone, with the application's block, threshold and scaling defaults, off until asked for, and one scale for both components instead of the application's one maximum per component.
Why: which of the application's arrow modes "gradient arrows" means; its per-component scale turns arrows away from the gradient.

Reviewed: 2026-12-28 -- accept all seven

## D-004 -- 2026-12-27 -- proposal -- accepted
What: "along" is a plot of the values on the line itself, beside the application's mean across the line and its cross-section at one position.
Why: the application has no plot along the line, and the request names one.

Reviewed: 2026-12-28 -- accept all seven

## D-005 -- 2026-12-27 -- proposal -- accepted
What: one surface style (filled and meshed) and a reset button; no view-fitting buttons, no fast interpolation, no sample-count mode, no switches to hide a curve; profile defaults stay as the page samples today.
Why: how much of the application's controls "full profile view" and "only one drawing style" cover.

Reviewed: 2026-12-28 -- accept all seven

## D-006 -- 2026-12-27 -- WP-002 -- accepted
What: an `arrows` request whose cell cuts the image into more than ten million blocks is refused. A `profile` that would take more than a hundred million samples in all (offsets times samples along the line) is refused. A `surface` that would read more than a thousand million pixels over all its positions is refused. `line_samples` keeps the library's ten million values.
Why: a client chooses these sizes, and one request must not exhaust the memory or the machine; raw pixels have no pixel limit of their own.

Reviewed: 2026-12-28 -- accept all seven

## D-007 -- 2026-12-27 -- 3.1 -- accepted
What: the page starts its arrows with blocks of 8 pixels; a session and a request keep blocks of 1, and the control takes any size. It narrows D-003 for the page.
Why: at 1 pixel the arrows are thin marks that can be read only zoomed far in.

Reviewed: 2026-12-28 -- accept all seven
