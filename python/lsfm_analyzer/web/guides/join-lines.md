# Join broken lines

Detectors often split one edge into several short pieces. This tool merges pieces
that lie nearly on one line.

## When two lines are joined

All of these have to hold:

```
max_dist: the nearest two ends
    A =====●    ●===== B

angle_error: the angle between A and B

distance_error: how far B's middle lies beside A
    A ===================
                  |
            B =====

parallel_error: the gap along A
    A =====   gap   ===== B
```

With `use_gradient`, a pair whose gap is larger than `parallel_error` is still
joined if the gradient along the connection is strong enough. The angle, distance
and end checks still apply.

The pairs are merged over and over until none is left.

## Steps

1. Open the tool in the tab `Lines` and press **Run**. The line count drops.
2. Look at the result and use **Show before** to compare.
3. For more joining, raise `parallel_error` and `max_dist`; for less, lower
   `angle_error`. **Undo** and run again.

## Values

| Value | Default | Meaning |
|-------|---------|---------|
| `max_dist` | 20 | largest distance between two ends, in pixels |
| `angle_error` | 5 | largest angle between the lines, in degrees |
| `distance_error` | 3 | largest distance beside each other, in pixels |
| `parallel_error` | 10 | largest gap along the lines without the gradient |
| `merge` | `endpoints` | connect the outermost ends, or `average` the two |
| `use_gradient` | off | bridge larger gaps where the gradient is strong |
| `accuracy` | 2 | pixels between two samples of the gradient |
| `threshold` | 50 | least mean Sobel magnitude; a step of one gray value has 4 |

Running [Optimize position](optimize-position.md) first aligns the pieces and
makes joining more reliable.
