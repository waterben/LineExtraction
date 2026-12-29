# 3D lines

3D lines are computed from the matches, so [match](matching.md) the lines first.

## Calibration

Under **Calibration**, enter the values of a rectified pair: the focal length
and the center in pixels of the loaded pictures, and the baseline, the distance
of the two cameras. `center x right` is for a right camera with another center.
Press **Use for a rectified pair**, or choose a Middlebury `calib.txt` instead.
The baseline sets the unit of the 3D lines.

## Reconstruct

Press **Reconstruct**. A match gets no 3D line where the line runs nearly along
the epipolar line, a row of a rectified pair, as its depth is then open, or
where it would lie behind a camera. The status counts both.

## Look around

A drag turns the lines, Shift-drag moves them and the wheel zooms. A click
selects the match of a line, and **Front view** looks the way the left camera
does. `color` shows the depth or the match's descriptor distance. **L** and
**R** mark the two cameras.

## Save

**Save OBJ** and **Save CSV** write the 3D lines.
