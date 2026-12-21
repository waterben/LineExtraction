# Decisions

## D-001 -- 2026-12-21 -- WP-002 The switched phase congruency operators -- defaulted

What: `SwitchedPhaseCongruency` refuses noise method -2, the Rayleigh mode, and
takes -1 (the median) or a fixed threshold. `PCLgf`, `PCSqf` and `rayleighMode`
stay as they are.
Why: `rayleighMode` in `libs/utility` writes past the end of its array for some
images and throws for a black one. Running it from a new public class and from
Python would make that reachable; repairing it changes a CPU operator, which this
change does not do. The method can be allowed once the function is repaired.
