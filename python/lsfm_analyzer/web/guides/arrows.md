# Arrows

The arrows show the gradient of the prepared image: the direction in which it
brightens, and how strongly. An edge runs at right angles to them.

The image is cut into blocks, and each block with enough gradient has one arrow
along its mean gradient, from the darker to the brighter side.

| Value | Meaning |
|-------|---------|
| `source` | what the arrows show, see below |
| `cell` | width of a block in pixels; larger gives fewer, coarser arrows |
| `threshold` | mean magnitude, or mean energy, a block needs to have an arrow |
| `scaled` | arrow length follows that mean |

`color` changes the drawing alone. Use a `cell` of 5 to 10 for an overview and 1
to 3 for detail, and raise `threshold` to hide noise.

## Phase arrows

A detector with a quadrature filter, such as `LsdEL QFSt Odd`, also gives the
phase of each pixel. Choose it as `source` and detect.

- `phase`: the arrow points at the block's mean phase, weighted by the energy.
  Right is a step edge, down or up is a line.
- `phase + direction`: each pixel's phase is first turned by its gradient
  direction.

The `threshold` is then an energy, whose scale differs from filter to filter.
