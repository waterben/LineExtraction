# Decisions

## D-001 -- 2026-12-23 -- proposal -- defaulted
What: the corner rule is off by default, and so is the gap search.
Why: should `LsdChains` turn them on, since they help? With the default parameters the corner rule trades recall for precision, and the detector promises `LsdCC`'s defaults. A preset for `LsdChains` is the place to turn both on.

## D-002 -- 2026-12-23 -- proposal -- defaulted
What: the constructor and the Python classes take the arguments in `LsdCC`'s order, with the largest gap before the error distance.
Why: should the new arguments go to the end, so that existing calls keep their meaning? The class exists only on the `cuda` branch and in no release, so this is the last moment to give both detectors one order. A call with the old order and a policy no longer compiles; one with four numbers would.

## D-003 -- 2026-12-23 -- proposal -- defaulted
What: thick pixels, the complex search and the second turn are not built.
Why: should they exist as options, for the sake of `LsdCC`'s settings? The backlog asked for each only if it gains accuracy on York Urban, and none does.
