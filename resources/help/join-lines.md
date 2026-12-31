## What it does

Detectors often split one edge into several short pieces. Joining merges pieces that lie nearly on one line.

## When two lines are joined

All of these have to hold:

```
end distance: the nearest two ends
    A =====●    ●===== B

angle error: the angle between A and B

distance error: how far B's middle lies beside A
    A ===================
                  |
            B =====

parallel error: the gap along A
    A =====   gap   ===== B
```

With the gradient switched on, a pair whose gap is larger than the parallel error is still joined if the gradient along the connection is strong enough on average. The end distance, angle and distance checks still apply.

The pairs are merged over and over until none is left.

## The joined line

```
connecting the outermost ends
  before:   A ●════●         ●════● B
  after:    M ●════════════════════●

averaging the two
  before:   A ●════●
                     ●════● B
  after:      M ●═══════════●
```
