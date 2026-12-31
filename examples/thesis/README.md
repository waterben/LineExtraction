# Thesis Examples

Programs that make the figures of the thesis chapters.

[← Back to Examples](../README.md)

## Examples

| Bazel Target | Source | Description |
|---|---|---|
| `derivative` | [derivative_filters.cpp](src/derivative_filters.cpp) | Magnitude of the Sobel and response of the Laplace filter |
| `pyramid` | [pyramid.cpp](src/pyramid.cpp) | Gaussian blur at two scales and the differences between them |
| `thesis_edge_segment_examples` | [edge_seg.cpp](src/edge_seg.cpp) | Edge segments of every linking method, and their NFA validation |
| `thesis_imgproc_threshold_examples` | [threshold.cpp](src/threshold.cpp) | Global, tiled and dynamic Otsu thresholds with their runtime |
| `thesis_zc_examples` | [zc_example.cpp](src/zc_example.cpp) | Laplace response and zero crossings |

## Building & Running

```bash
# Writes results/chapter_02/ in the current directory
bazel run //examples/thesis:derivative
bazel run //examples/thesis:pyramid -- image.jpg

# These three write their figures only on request
bazel run //examples/thesis:thesis_edge_segment_examples -- --write-visuals
bazel run //examples/thesis:thesis_zc_examples -- --write-visuals --output figures/zc
bazel run -c opt //examples/thesis:thesis_imgproc_threshold_examples -- --verbose --input image.jpg
```

Without an image they use `resources/windmill.jpg`. The threshold example measures runtimes: build it with
`-c opt`, and expect it to run for about a minute.

## See Also

- [Thesis evaluations](../../evaluation/thesis/README.md) — The tables of the thesis
