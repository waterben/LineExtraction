# Profile sliders

A profile sets a detector's main parameters from four intuitive values and two
factors, without your knowing the parameters behind them.

## Sliders

All four run from 0 to 100. At 50, a detector has its `balanced` preset.

| Slider | Higher means |
|--------|--------------|
| `detail` | more segments, including fine features |
| `gap tolerance` | wider gaps in edge chains are bridged |
| `min length` | shorter segments are dropped |
| `precision` | lines follow the edge pixels more closely |

## Factors

| Factor | Meaning |
|--------|---------|
| `contrast factor` | multiplies thresholds that depend on contrast; below 1 for a faint image |
| `noise factor` | multiplies thresholds that depend on noise; above 1 for a noisy image |

## Steps

1. **Apply** sets the detector's parameters from the sliders and detects. Until
   then no parameter changes.
2. **Auto from image** sets sliders and factors to what suits the image. Press
   **Apply** afterwards.
3. Fine-tune: more `detail` if fine features are missing, more `gap tolerance` if
   edges come apart, less `min length` if short lines are dropped.
4. **Reset** puts the sliders back to 50 and the factors to 1.

## The image's properties

While the section is open, four properties of the image are stated, each from 0
to 1.

| Property | How it is measured |
|----------|--------------------|
| contrast | standard deviation of the gray values |
| noise | median absolute deviation of the Laplacian |
| edge density | share of pixels with a strong gradient |
| dynamic range | spread from the 5th to the 95th percentile |

An image like most photos gets 50 on every slider and factors of 1. Only unusual
properties move them: noise lowers `detail` and raises `gap tolerance`,
`min length` and the `noise factor`, and contrast moves the `contrast factor`.

A detector without a profile has these controls disabled. See also
[the detector](detector.md).
