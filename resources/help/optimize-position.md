## What it does

Optimizing moves a detected line to where its edge is strongest, to a fraction of a pixel. It searches over two degrees of freedom, a shift along the normal and a rotation about the center, for the position with the highest mean gradient magnitude along the line.

```
  detected line    o=================o
  search           shift it and turn it
  best position  o=================o
                 (highest mean gradient)
```

A larger range lets a line that sits far off reach the true edge, but also lets it jump to a neighboring one. After a good run, the peak of the line's profile is sharper and lies at 0.
