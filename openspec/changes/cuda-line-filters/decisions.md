# Decisions

## D-001 -- 2026-12-22 -- proposal -- defaulted
What: the switched filters repeat the CPU filters' results as they are, including the pairs `MotionLineFilter` loses because it compares the angles 359 and 1 degree as 358 degrees apart.
Why: should the GPU filter find those pairs? It promises the CPU's result, and a repair belongs into `lib_lfd`, where it changes the results of the motion matcher; it goes to the backlog.

## D-002 -- 2026-12-22 -- proposal -- defaulted
What: a moved line of the previous frame that leaves the grid of bins of the motion filter is refused with an error that names it.
Why: should it be left out silently? `MotionLineFilter` stops the program there or throws, so there is no result to equal, and dropping lines unasked would hide a wrong movement.
