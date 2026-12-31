# Arrows

<!-- help:include ../../../../resources/help/arrows.md -->

| Value | Meaning |
|-------|---------|
| `source` | what the arrows show, see below |
| `cell` | width of a block in pixels; larger gives fewer, coarser arrows |
| `threshold` | mean magnitude, or mean energy, a block needs to have an arrow |
| `scaled` | arrow length follows that mean |

`color` changes the drawing alone.

## Phase arrows

A detector with a quadrature filter, such as `LsdEL QFSt Odd`, gives the phase.
Choose it as `source`, as `phase` or `phase + direction`, and detect. An arrow is
the block's mean phase, weighted by the energy, and the `threshold` is then an
energy, whose scale differs from filter to filter.
