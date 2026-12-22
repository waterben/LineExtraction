# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- fa1e3eb.. -- WP-003 Score graph matching on photos with depth

- `fix` `python/lsfm/synthetic/depth_transfer.py` and the report: an edge with depth on one side only gets that depth, which nothing said and the report denied. Fixed: both say it, `test_outline_against_nothing_keeps_its_depth` covers it, and a run that leaves such points out is reported beside the result: the gain over LBD stays (0.262 to 0.499), the descriptor adds 0.010 and raises six scenes instead of four.
- `fix` `evaluation/python/reports/line_graph_report.md`: it said the descriptor costs nothing on photos, but the 30 best matches get slightly worse. Fixed.
- `fix` same file: the rules both answers rest on were missing. Fixed.
- `fix` same file: the time per HPatches pair was not that of the log. Fixed: 0.3 s.
- `fix` same file: a figure over all angles stood under large angles. Fixed.
- `fix` `evaluation/python/tools/line_graph_benchmark.py`: the hint for missing ETH3D scenes left out which. Fixed.
- `fix` `python/lsfm/synthetic/tests/test_depth_transfer.py`: the test of reduced depth could not notice a shifted lookup. Fixed: the wall is seen at an angle; a lookup shifted by one image pixel, and one shifted by a block, now fail it.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 17cec0a.. -- WP-002 Fetch ETH3D scenes with their depth

- `fix` `tools/scripts/setup_eth3d.sh`: a failed extraction or copy was recorded as success. Fixed: both stop the scene, and the converter refuses a scene in which a photo has no depth map; `test_refuses_a_scene_with_a_depth_map_missing`.
- `fix` same file: a missing Python environment was noticed only after the download. Fixed: checked first, NumPy included.
- `fix` same file: a scene could be skipped although its `cameras.json` was old or listed no depth. Fixed: only downloads are skipped, the conversion always runs and keeps depth that is there; `test_keeps_the_depth_of_an_earlier_run`.
- `fix` `tools/scripts/tests/test_convert_eth3d.py`: the tests did not pin the terms of the distortion or the camera centers. Fixed: `test_distortion_takes_every_term_from_its_place`, `test_angle_of_a_pair_uses_the_turned_camera`.
- `fix` `tools/scripts/setup_eth3d.sh`: `--type test --depth` fetched training scenes. Fixed: refused, and `resources/README.md` no longer shows `--type test`, which has no effect.
- `fix` `resources/README.md`: it forbade committing anything derived from the data, figures included. Fixed: files converted from it.
- `fix` same file: the layout left out a folder. Fixed: the script deletes `dslr_calibration_jpg/` after the conversion.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 06d81f3.. -- WP-001 Give LsdCC and LsdCP one support range per segment

- `fix` `libs/lsd/include/lsd/lsd_cc.hpp`, `lsd_cp.hpp`: the ranges ran against their own segments, unlike those of every other `LsdExt` detector, and the test hid it. Fixed: `first()` is the start of the segment and `last()` its end; `LsdSupport.EverySegmentRunsFromTheFirstToTheLastOfItsSupport` checks it for all five detectors.
- `fix` `libs/lsd/include/lsd/lsd_cc_base.hpp`: a comment line longer than the format allows. Fixed.
