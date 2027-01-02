# Decisions

## D-001 -- 2026-12-22 -- proposal -- defaulted

What: for noise method -2 the bound on phase congruency holds only where the
amplitudes of the CPU and the GPU have the same fullest histogram bin.
Why: the Rayleigh mode is the center of the fullest of 50 bins. The amplitudes of
the two backends differ by rounding, so where two bins are almost equally full the
mode can jump from one to the other, and no tolerance on the amplitude prevents
that. Keeping the CPU's definition was preferred to a smoother estimate of its own.

## D-002 -- 2026-12-22 -- WP-001 Take the Rayleigh noise estimate -- defaulted

What: `hist` in `libs/utility` finds the bin of a value from its size. The counts,
and with them the results of `PCLgf` and `PCSqf`, stay the same.
Why: comparing each value with all 50 bins takes about 120 ms for a 1920x1080 image
on one core, three times what the whole operator takes on a GTX 1060. The estimate
would have cost the device path its advantage.
