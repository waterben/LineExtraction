## Reading the profile

The profile shows the values across the selected line, a few pixels to each side of it. On the gradient magnitude it tells how well the line sits on an edge.

```
  values
    │        /\
    │       /  \       a narrow peak at 0:
    │  ____/    \____  the line is on the edge
    └─────────────────  offset across the line
     -range   0   +range
```

- A sharp peak at 0 confirms a well placed edge.
- A broad or shifted peak means the line is a little off.
- A flat or ragged profile suggests a false or weak line.
- Two peaks point to a neighboring edge.

One curve is the mean over the whole line, and the band is one standard deviation around it. A second, red curve can show the cross-section at one position along the line. Where it differs much from the mean, the edge changes along the line, fading or crossing another one.
