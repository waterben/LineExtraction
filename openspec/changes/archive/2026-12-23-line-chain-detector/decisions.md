# Decisions

## D-001 -- 2026-12-22 -- proposal -- defaulted
What: the detector is called `LsdChains`, its operation `lsd.chains`.
Why: which name should the new detector have? ADR 0100 asks for one of its own, since its segments are not `LsdCC`'s. The name says what is special about it, the chains, and follows the `Lsd` prefix of every detector.

## D-002 -- 2026-12-22 -- proposal -- defaulted
What: `imageData()` stays empty, on both backends.
Why: should the detector give the gradient images as `LsdCC` does? On the device they would have to be downloaded for every image, 16 MB at 1920x1080 for the two derivatives and the magnitude, which nobody may read. A descriptor that needs them takes them from `SwitchedGradient`.
