# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- 24c48d1.. -- WP-002 Describe a segment by the segments around it -- clean

## 2026-12-22 -- fresh-context reviewer (task loop) -- 24c48d1.. -- WP-001 Score junctions on photos and rendered scenes

- `fix` `evaluation/python/tools/junction_benchmark.py`: the photo annotations put the center of the first pixel at 0.5 (Wireframe) and 1 (York Urban), the detector puts it at 0, so York Urban carried a 1.4 px error. Fixed: the annotations are moved to the detector's convention, all figures were measured again, and the same offset in the shared ground truth files is a backlog item.
- `fix` `python/lsfm/synthetic/evaluation.py`: an end beside another segment, within the tolerance of its end along it but farther from the end point itself, was neither. Fixed: a cluster lies on a segment anywhere between its ends; `test_end_beside_another_segment_near_its_end`.
- `fix` `evaluation/python/tools/junction_benchmark.py`: the projection of points was written again in NumPy. Fixed: `le_geometry.CameraHom_f64` projects them.
- `fix` `evaluation/python/reports/line_graph_report.md`: "falls to about a fifth" could be read as a fifth of the recall. Fixed: the figures are named.
