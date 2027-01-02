# Decisions

## D-001 -- 2026-12-21 -- WP-002 The switched phase congruency operators -- defaulted

What: `SwitchedPhaseCongruency` refuses noise method -2, the Rayleigh mode, and
takes -1 (the median) or a fixed threshold. `PCLgf`, `PCSqf` and `rayleighMode`
stay as they are.
Why: `rayleighMode` in `libs/utility` writes past the end of its array for some
images and throws for a black one. Running it from a new public class and from
Python would make that reachable; repairing it changes a CPU operator, which this
change does not do. The method can be allowed once the function is repaired.

## D-002 -- 2026-12-22 -- WP-004 Python and benchmark rows -- defaulted

What: the results of the frequency-domain operators are recorded over 10 runs
per image, and `evaluation-gpu-benchmark` allows that with the number stated.
The other tasks keep their 50 runs.
Why: a single run of a CPU class takes up to 15 s at 6048x4032, so 50 runs of
the five rows of three operators take about two and a half hours on oxygen for
nine images. The standard deviations over 10 runs are mostly 1 to 5 percent, far
below the differences the table is read for.
