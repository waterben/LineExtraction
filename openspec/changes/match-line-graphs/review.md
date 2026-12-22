# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- f0a66ae.. -- WP-004 Compare graph matching with LBD alone

- `fix` `evaluation/python/tools/line_graph_benchmark.py`: the rendered views had the edges of the scene drawn into them, hidden ones too, so they did not test matching across depth. Fixed: clean views with occlusion, from all around the scene; the figures were measured again, and the top 30 is left out where there are too few segments.
- `fix` `evaluation/python/reports/line_graph_report.md`: the reading said more than the tables. Fixed: rewritten with the new figures, each statement limited to the set that shows it.
- `fix` same file and the tool: 750 is the number of segments of at least 15 px, not of all. Fixed.
- `fix` same file: the edge thresholds could be read as the defaults. Fixed: both are named.
- `fix` same file: the rule for segments on no listed line did not match the code. Fixed.

## 2026-12-22 -- fresh-context reviewer (task loop) -- d9559c3.. -- WP-003 Match the segments and junctions of two graphs

- `fix` `libs/lfd/tests/test_line_graph_matcher.cpp`: the tests passed without the neighbors' support, and hardly noticed a missing angle, offset or normalization term, or missing wrapping of angles. Fixed: `TellsEqualLookingSegmentsApart` leaves the graph descriptor out, and three tests compare distances with closed forms. Each of four such mutations now fails at least one test.
- `fix` `libs/lfd/include/lfd/LineGraphMatcher.hpp`: `directedSegments` built the turned segment by hand. Fixed: it calls `LineSegment::normalFlip`.
- `fix` `libs/lfd/python/src/line_graph_matcher_binding.cpp`: a failed conversion of the appearance array lost its error. Fixed; `test_failed_conversion_keeps_its_error`.
- `fix` `libs/lfd/include/lfd/LineGraphMatcher.hpp`: a `context_weight` beyond the range of float gave NaN distances. Fixed: the constructor refuses it; `RejectsBadOptions`.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 24c48d1.. -- WP-002 Describe a segment by the segments around it -- clean

## 2026-12-22 -- fresh-context reviewer (task loop) -- 24c48d1.. -- WP-001 Score junctions on photos and rendered scenes

- `fix` `evaluation/python/tools/junction_benchmark.py`: the photo annotations put the center of the first pixel at 0.5 (Wireframe) and 1 (York Urban), the detector puts it at 0, so York Urban carried a 1.4 px error. Fixed: the annotations are moved to the detector's convention, all figures were measured again, and the same offset in the shared ground truth files is a backlog item.
- `fix` `python/lsfm/synthetic/evaluation.py`: an end beside another segment, within the tolerance of its end along it but farther from the end point itself, was neither. Fixed: a cluster lies on a segment anywhere between its ends; `test_end_beside_another_segment_near_its_end`.
- `fix` `evaluation/python/tools/junction_benchmark.py`: the projection of points was written again in NumPy. Fixed: `le_geometry.CameraHom_f64` projects them.
- `fix` `evaluation/python/reports/line_graph_report.md`: "falls to about a fifth" could be read as a fifth of the recall. Fixed: the figures are named.
