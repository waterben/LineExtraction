# Decisions

## D-001 -- 2026-12-22 -- proposal -- defaulted

What: for noise method -2 the bound on phase congruency holds only where the
amplitudes of the CPU and the GPU have the same fullest histogram bin.
Why: the Rayleigh mode is the center of the fullest of 50 bins. The amplitudes of
the two backends differ by rounding, so where two bins are almost equally full the
mode can jump from one to the other, and no tolerance on the amplitude prevents
that. Keeping the CPU's definition was preferred to a smoother estimate of its own.
