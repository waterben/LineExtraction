# Image Analyzer

Quantitative image property analysis and detector profile suggestions.

[← Back to Line Analyzer](../../README.md)

## Overview

Analyzes the loaded source image to compute quantitative properties and suggest optimal detector profile settings. This is a read-only diagnostic panel — it does not modify lines or detector parameters directly. Uses the [`ImageAnalyzer`](../../../../libs/algorithm/README.md#imageanalyzer) from `libs/algorithm`.

<!-- help:include ../../../../resources/help/image-properties.md -->
<!-- help:start-ignore -->
Shared with the web Line Analyzer: [image-properties.md](../../../../resources/help/image-properties.md).
<!-- help:end-ignore -->

## Operations

| Button | Action |
|--------|--------|
| **Analyze** | Run image analysis and update all property and suggestion fields |

## Workflows

### Automatic Analysis (on Image Load)

1. **Load an image** in the Analyzer and click **"Load"**.
2. The Image Analyzer **automatically runs** when `sourcesChanged` fires. All four image properties (contrast, noise level, edge density, dynamic range) and the six suggested profile values update without any user action.
3. **Read** the results to understand the image characteristics before configuring detector parameters.

### Manual One-Shot Analysis

1. **Open the Image Analyzer panel** after loading an image.
2. **Click "Analyze"** (`pb_analyze`) to explicitly trigger the analysis. This is useful if you changed the preprocessing options (scale, noise, blur) after the initial load and want to re-analyze.
3. **Read** the image properties and profile suggestions.

### Using Suggestions with Detector Profile

1. **Open the Image Analyzer** and note the suggested values (Detail, Gap Tolerance, Min Length, Precision, Contrast Factor, Noise Factor).
2. **Open the [Detector Profile](../detector_profile/README.md) panel.**
3. **Manually enter** the suggested values into the corresponding sliders and factor fields. Alternatively, click **"Auto from Image"** in the Detector Profile panel, which performs the same analysis internally and sets the values automatically.
4. **Apply** and **Process** as described in the Detector Profile workflow.

## Use Case

Understand the characteristics of the current image before configuring detector parameters. The suggested profile values can be manually entered into the Detector Profile panel, or you can use the Detector Profile panel's **Auto from Image** button which performs the same analysis internally.

<!-- help:start-ignore -->
## Algorithm

See the [Algorithm Library documentation](../../../../libs/algorithm/README.md#imageanalyzer) for the full `ImageAnalyzer` API, property derivation logic, and `ProfileHints` suggestion heuristics.

## Files

| File | Purpose |
|------|---------|
| [image_analyzer_panel.h](image_analyzer_panel.h) | Panel class declaration (inherits `LATool`) |
| [image_analyzer_panel.cpp](image_analyzer_panel.cpp) | ImageAnalyzer integration, property display |
| [image_analyzer_panel.ui](image_analyzer_panel.ui) | Qt Designer layout |

## Dependencies

- **Analyzer** — source image access, image change signals
- **libs/algorithm** — [`ImageAnalyzer`](../../../../libs/algorithm/README.md#imageanalyzer), `ImageProperties`, `ProfileHints`
<!-- help:end-ignore -->
