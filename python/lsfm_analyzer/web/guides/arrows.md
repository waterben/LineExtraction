# Gradient arrows

The arrows show the gradient of the prepared image: the direction in which it
brightens, and how strongly. An edge runs at right angles to them.

The image is cut into blocks, and each block with enough gradient has one arrow
along its mean gradient, from the darker to the brighter side.

| Value | Meaning |
|-------|---------|
| `cell` | width of a block in pixels; larger gives fewer, coarser arrows |
| `threshold` | mean Sobel magnitude a block needs to have an arrow |
| `scaled` | arrow length follows the magnitude |

`color` changes the drawing alone. Use a `cell` of 5 to 10 for an overview and 1
to 3 for detail, and raise `threshold` to hide noise.
