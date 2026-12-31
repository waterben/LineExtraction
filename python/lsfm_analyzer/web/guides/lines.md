# Editing lines

## Select

Click a line in the image or in the table. It is marked in both. `table columns`
shows each line's end points, length and angle, or its geometry: distance from
the origin, normal and center.

## Change the selected line

| Control | Effect |
|---------|--------|
| `shift (px)` | moves the line along its normal |
| `rotate (°)` | turns it about its center, clockwise on screen |
| `start (px)`, `end (px)` | move an end point along the line |

Use the sliders, or type a larger value into the number field. In the image, drag
an end handle to move that end, or drag the line to move it as a whole.

The image, the profile and the surface show the moved line at once. **Keep** makes
the move a step, **Reset** drops it.

## All lines

**Flip normals** gives every line the opposite normal and swaps its end points,
**Flip direction** swaps the end points alone. Below them are the tools
[Optimize position](optimize-position.md), [Join broken lines](join-lines.md) and
[Filter by significance](significance.md).

## Steps

Every change is a step. **Undo** takes back the last one, and **Show before**
draws the lines of before it in cyan. A new detection discards the steps;
**Repeat N steps** then runs the tool steps again on the new lines.

## Save

**Save CSV** writes `x1,y1,x2,y2,normal_x,normal_y` of the current lines.
**Python script** shows code that repeats your detection and steps.
