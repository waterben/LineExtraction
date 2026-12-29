# Matching two pictures

## Load

Choose or drop one picture in each half. Both zoom and pan as one: the wheel
zooms, a drag pans and **Fit** shows both again. Each picture has its own
detector settings, beside the views on the page of two pictures.

## Match

Press **Match**. Each line is in one match at most, and matched lines share a
color. `all links` shows or hides the links between them.

| Matcher | How it matches |
|---------|----------------|
| `lbd` | the look of each line (LBD descriptor), each line the other's best |
| `pairwise` | the largest group of look-alike lines that lie to each other alike |
| `graph` | each line and its neighborhood of connected lines |
| `stereo` | rectified pairs only: the same rows, further left in the right picture |

**Values** holds what the chosen matcher takes; each value's tooltip says what
it does. Lines shorter than `min_length` pixels are not matched.

## Change matches

Click a line to select it and its partner. **Remove match** ends the selected
match. To join two lines, click one in each picture, with Shift if the second
has a match, and press **Join the two lines**.

## Save

**Save CSV** writes the matches. See also [3D lines](lines-3d.md).
