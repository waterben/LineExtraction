# Continuity Optimizer

Optimize line segment continuity by merging collinear fragments and optionally bridging gaps with gradient evidence.

[← Back to Line Analyzer](../../README.md)

<!-- help:include ../../../../resources/help/join-lines.md -->
<!-- help:start-ignore -->
Shared with the web Line Analyzer: [join-lines.md](../../../../resources/help/join-lines.md).
<!-- help:end-ignore -->

This is [`LineContinuityOptimizer`](../../../../libs/algorithm/README.md#linecontinuityoptimizer).
The gradient is switched on with the **Gradient Connection** checkbox and needs
the gradient of a detection run. **Max. Distance** is the end distance, and also
the radius in which connections are searched.

## Controls

### Merge Parameters

| Control | Description | Default |
|---------|-------------|---------|
| **Max. Distance** | Maximum endpoint distance (px) between merge candidates. Also used as search radius for gradient connection. | 10.0 |
| **Angle Error** | Maximum angle difference (deg) between candidate segments. Also used as angle limit for gradient connection. | 5.0 |
| **Distance Error** | Maximum perpendicular distance (px) | 3.0 |
| **Parallel Error** | Maximum gap along the line direction (px) | 10.0 |
| **Merge Type** | "Endpoints" connects outermost endpoints; "Average" fits averaged geometry | Endpoints |

### Gradient Connection (optional)

Enable the **Gradient Connection** checkbox to activate gradient-assisted gap bridging. All geometric constraints still apply — the gradient merely provides additional evidence to bridge gaps where the parallel error alone would reject the pair.

| Control | Description | Default |
|---------|-------------|---------|
| **Accuracy** | Sampling step (px) along the connecting path | 2.0 |
| **Threshold** | Minimum average gradient magnitude along the connection | 2.0 |

### Button

| Button | Action |
|--------|--------|
| **Run** | Execute the optimizer (single iterative loop with geometry + optional gradient) |


## Prerequisites

- **Merge** requires only detected lines — no image data needed.
- **Gradient Connection** requires a gradient magnitude source (`mag`, `qmag`, or `nmag`) from the current detection run, or a source image from which gradients are computed via Sobel.

## Workflows

### Quick Optimization

1. **Detect lines** in the Analyzer.
2. **Open the Continuity Optimizer** panel.
3. **Leave defaults** or adjust parameters for your scene.
4. **Enable "Gradient Connection"** if gradient sources are available.
5. **Click "Run"**. The unified iterative loop merges collinear fragments and optionally bridges gradient-supported gaps in a single pass.
6. **Inspect** in the main plot — the line count decreases as fragments are merged and gaps bridged.

### Merge Only

1. **Detect lines** in the Analyzer.
2. **Open the Continuity Optimizer** panel.
3. **Ensure "Gradient Connection" is unchecked.**
4. **Adjust merge parameters:**
   - *Max. Distance* — start with 10, increase for wider gaps.
   - *Angle Error* — keep low (e.g., 5°) for strict collinearity.
   - *Distance Error* — perpendicular tolerance, typically 2–5 px.
   - *Parallel Error* — gap tolerance, typically 5–15 px.
   - *Merge Type* — "Endpoints" for most cases; "Average" for noisy data.
5. **Click "Run"**. The algorithm iteratively merges qualifying pairs until convergence.
6. **Inspect and iterate** — increase parameters and re-run for more aggressive consolidation.

### Full Evaluation Pipeline

1. **Detect lines** in the Analyzer.
2. **Optimize** with the [Precision Optimizer](../precision_optimizer/README.md) → better alignment makes merges more accurate.
3. **Run Continuity Optimizer** with gradient connection enabled → collinear fragments merge, remaining gaps bridge.
4. **Evaluate** in [Accuracy Measure](../accuracy/README.md) → compare pre- and post-processing metrics.

## Use Cases

- **Over-segmentation:** Single edges detected as multiple short fragments → merge consolidates them.
- **Noise-induced gaps:** Small breaks in edge chains → gradient connection bridges them with gradient evidence.
- **Structured scenes:** Buildings, roads, architectural elements with long straight edges benefit most from merging.
- **Occlusion boundaries:** Partial visibility creates gaps → gradient connection recovers continuity.

## Algorithm

See the [Algorithm Library documentation](../../../../libs/algorithm/README.md#linecontinuityoptimizer) for the full API.

<!-- help:start-ignore -->
## Files

| File | Purpose |
|------|---------|
| [continuity_optimizer.h](continuity_optimizer.h) | Panel class declaration (inherits `LATool`) |
| [continuity_optimizer.cpp](continuity_optimizer.cpp) | `LineContinuityOptimizer` integration |
| [continuity_optimizer.ui](continuity_optimizer.ui) | Qt Designer layout |

## Dependencies

- **Analyzer** — line data, image sources (gradient magnitude)
- **libs/algorithm** — [`LineContinuityOptimizer`](../../../../libs/algorithm/README.md#linecontinuityoptimizer) unified algorithm
<!-- help:end-ignore -->
