## Sliders and factors

A profile sets a detector's main parameters from four values and two factors, so that you need not know the parameters behind them. All four sliders run from 0 to 100. At 50, a detector has its `balanced` preset.

| Slider | Higher means |
|--------|--------------|
| detail | more segments, including fine features |
| gap tolerance | wider gaps in edge chains are bridged |
| min length | shorter segments are dropped |
| precision | lines follow the edge pixels more closely |

| Factor | Meaning |
|--------|---------|
| contrast factor | multiplies thresholds that depend on contrast; below 1 for a faint image |
| noise factor | multiplies thresholds that depend on noise; above 1 for a noisy image |

To fine-tune, raise detail if fine features are missing and gap tolerance if edges come apart, and lower min length if short lines are dropped.
