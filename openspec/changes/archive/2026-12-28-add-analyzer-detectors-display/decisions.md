# Decisions

No person was available while the change was proposed and refined. Each entry
is the most conservative option taken instead of asking.

## D-001 -- 2026-12-27 -- proposal -- accepted
What: the detectors are spelled as the preset file spells them (`LsdED`, `LsdES`, `LsdHough`, `LsdEL <variant>`), the new ones exist in double precision only, and `LsdEDTA` is left out.
Why: what "the detectors the Qt app offers" are in Python. The web version computes in double, and the application has `LsdEDTA` only when built with MSVC.

Reviewed: 2026-12-28 -- accept all ten

## D-002 -- 2026-12-27 -- proposal -- accepted
What: a profile leaves `grad_kernel_size` of an `LsdEL` variant alone, although the application applies it there too.
Why: the profile means the Sobel kernel; on a variant it would shrink the quadrature filter to 3.

Reviewed: 2026-12-28 -- accept all ten

## D-003 -- 2026-12-27 -- proposal -- accepted
What: moving a slider or `Auto from image` changes no parameter; a button applies the profile.
Why: when the sliders take effect; the application does the same.

Reviewed: 2026-12-28 -- accept all ten

## D-004 -- 2026-12-27 -- proposal -- accepted
What: only `LsdEL RCMG` reads color, a gray image is refused for it, and the page keeps showing the gray image.
Why: how far "color input" goes. Color anywhere else would change results of today.

Reviewed: 2026-12-28 -- accept all ten

## D-005 -- 2026-12-27 -- proposal -- accepted
What: the web server offers the contrib detectors as soon as `lsfm-contrib` is installed, with no further switch.
Why: whether using AGPL and research-only code needs its own opt-in; installing the package is that choice, as it is for its tools.

Reviewed: 2026-12-28 -- accept all ten

## D-006 -- 2026-12-27 -- proposal -- accepted
What: SUSAN's detector is in an extension module of its own, `le_lsd_susan`, not in `le_lsd_contrib`.
Why: one linked module would put research-only code under the AGPL's terms.

Reviewed: 2026-12-28 -- accept all ten

## D-007 -- 2026-12-27 -- proposal -- accepted
What: the contrib detectors keep Python's lock while they detect, so such a detection holds up other connections.
Why: the third-party code is not checked for shared state; releasing the lock could corrupt results.

Reviewed: 2026-12-28 -- accept all ten

## D-008 -- 2026-12-27 -- proposal -- accepted
What: the phase congruency filters in `libs/imgproc` refuse a number of scales outside 1 to 16.
Why: 100000 scales did not return in a probe. It narrows what the library accepts for every caller, not only the analyzer.

Reviewed: 2026-12-28 -- accept all ten

## D-009 -- 2026-12-27 -- proposal -- accepted
What: the display choices start as the page looks today (normals and marks off, although the application has both on), are not stored, and mark the start as well as the end. The grid lies over the image without axis labels. Color maps, hiding the image and interpolation are left out.
Why: which of the application's display controls the request's five cover, and with which defaults.

Reviewed: 2026-12-28 -- accept all ten

## D-010 -- 2026-12-27 -- proposal -- accepted
What: the edit of `third-party/contrib/README.md`, whose table of targets that reach third-party code would miss the SUSAN module, stays in the plan as the last task, 4.3, and stops the run for a person.
Why: the project's `vendored-code` stop covers the file and no grant covers the stop. Leaving the edit out would leave the license boundary drawn wrongly.

Reviewed: 2026-12-27 -- yes, edit that file

## D-011 -- 2026-12-27 -- 1.4 Bound the gradient mask -- accepted
What: RCMG and RMG in `libs/imgproc` refuse a mask size above 15, and RCMG on color images refuses to process when the mask and the rejection together compare more than 2^17 pairs per window (more than 4 rejected pairs at 15, 8 at 13, 17 at 11; none up to 9).
Why: a mask of 101 exhausted memory, and at 15 every rejected pair took about 8 s on a 256 x 256 image, up to 111 of them. It narrows what the library accepts for every caller, the application too, not only the analyzer.

Reviewed: 2026-12-28 -- accept all ten

## D-012 -- 2026-12-28 -- 4.3 Name the SUSAN module in two sentences -- accepted
What: the two sentences of `third-party/contrib/README.md` that name the users of SUSAN and the modules of the `lsfm-contrib` wheel also name `le_lsd_susan`.
Why: the approval of the table edit did not cover them, and without the module they understate what carries the research-only license.

Reviewed: 2026-12-28 -- yes, update both
