# Optimize position

<!-- help:include ../../../../resources/help/optimize-position.md -->

## Steps

1. Open the tool in the tab `Lines`.
2. Set how far a line may move, `shift` and `rotation`. Tick `selected_only` to
   optimize the selected line alone.
3. Press **Run**. The run is a step: **Undo** takes it back.
4. Check the line's [profile](line-profile.md). The
   [surface](quality-surface.md) shows the position it went to.

## Values

| Value | Default | Meaning |
|-------|---------|---------|
| `shift` | 1 | how far a line may move, in pixels either way |
| `rotation` | 1 | how far it may turn, in degrees either way |
| `interpolation` | `bilinear` | how values between pixels are read; the nearest modes seldom move a line |
| `selected_only` | off | the selected line alone |
| `source` | `sobel` | the Sobel magnitude, or `mag`, the detector's layer |
| `search` | `l-bfgs-b` | how the position is searched; `bfgs` and `cg` only in bindings built with cppoptlib, which the released ones are not |
| `auto_rotation` | off | the rotation range follows the detector's gradient kernel size instead |
| `step` | 1 | pixels between two samples along a line |
| `points` | 0 | number of samples along a line, 0 to use `step` |
| `fast` | off | read at whole pixels |
| `stop` | `delta` | stop on a small change of the value, or of the `gradient` |
| `stop_delta` | 1e-7 | how small |
| `max_iterations` | 0 | upper bound, 0 for the library's own |
