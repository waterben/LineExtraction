---
summary: Nine detectors with presets, and four more, turn the edges of an image into line segments, by linking edge pixels, by growing regions or by voting.
code:
  - libs/lsd
thesis: changed
reports:
  - detector-scores
  - detector-fixes
  - thesis-runtime
---
# Line detectors

## Idea

A line segment shows in an image as a run of pixels whose gradients point the same way.
The detectors differ in how they gather these pixels. Every one takes an image and
returns segments with sub-pixel end points, so one can replace another.

## How it works

| Detector | How it gathers the pixels of a line |
| --- | --- |
| `LsdCC` | Links the thinned edge pixels to chains and splits them where they leave the line between their ends |
| `LsdCP` | Like `LsdCC`, and describes a chain by short patterns of steps while it links |
| `LsdEL` | The modular form of `LsdCC`: edge source, linking, validation, splitting and fitting can each be replaced |
| `LsdEP` | Like `LsdEL`, linking by patterns |
| `LsdBurns` | Sorts the pixels by the direction of their gradient and joins neighbors of one direction to regions |
| `LsdFBW` | Grows regions of a similar direction from the pixels with a strong gradient |
| `LsdFGioi` | The LSD of Grompone von Gioi et al.: grows regions and keeps those that chance hardly explains |
| `LsdEDLZ` | EDLines of Akinlar and Topal: draws edges between anchor points and fits lines to them |
| `LsdHoughP` | OpenCV's probabilistic Hough transform on the edge pixels |

`LsdHough`, `LsdLd` and `LsdLdES` trace the edges along the lines of a Hough transform.
`LsdEDTA` calls the first edge drawing library of its authors, which is not part of this
repository. These four have no presets and were not scored.

`LsdFGioi` and `LsdEDLZ` wrap third-party code under other licenses. They are built
as separate targets, which the rest of the library does not need
([licenses](../LICENSES.md)). How to call each detector is in the
[library's README](../../libs/lsd/README.md).

**Which one to take:** `LsdFGioi`, `LsdCC` and `LsdFBW` find lines best, and `LsdCC`
needs a tenth of the time of `LsdFGioi`. Take `LsdEL` to put a detector of your own
together. The nine in the table need fitting settings: use a [preset](detector-presets.md)
instead of the defaults.

## Limits

- The defaults find nearly every edge, so most detectors return thousands of short
  segments for a photo.
- Even with a preset, the six best detectors find about 60 % of the length a person
  marks, and break some lines into pieces.
- `LsdHoughP` stays far behind the others on photos.

## Since the thesis

The thesis describes the methods and compares their run times on one machine. It has
no scores against marked lines. Since then:

- The detectors are scored on photos in which every line is marked.
- Several detectors return other lines than in the thesis, because defects were
  repaired. [Since the thesis](../since-the-thesis.md) lists them.
- Settings that would crash a detector are refused.

## Sources

- The thesis, chapters 7 and 8.
- J. B. Burns, A. R. Hanson, E. M. Riseman, "Extracting Straight Lines", IEEE TPAMI 8(4),
  1986.
- R. Grompone von Gioi, J. Jakubowicz, J.-M. Morel, G. Randall, "LSD: A Fast Line Segment
  Detector with a False Detection Control", IEEE TPAMI 32(4), 2010.
- C. Akinlar, C. Topal, "EDLines: A real-time line segment detector with a false detection
  control", Pattern Recognition Letters 32(13), 2011.
