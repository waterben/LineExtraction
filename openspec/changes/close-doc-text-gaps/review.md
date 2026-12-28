## 2026-12-28 -- fresh-context reviewer (task loop) -- 6a2963e.. -- WP-001 Correct what the documentation says wrongly

Five `fix` findings, no `decide` finding. All are fixed in this commit.

1. `libs/lfd/README.md` said every line matcher takes options by name; two do
   not. It now names the classes that do.
2. `libs/lfd/README.md`'s class hierarchy named classes that do not exist.
3. `libs/lsd/README.md`'s Burns example called `gradientThreshold`, which
   `LsdBurns` does not have.
4. `libs/lsd/tests/test_lsd_implementations.cpp` still expanded the name as
   "Fast Gioi". The file is outside the task's `Change:` list and is changed for
   this comment alone.
5. The NFA value of `LsdFGioi` was described as the number of false alarms; it is
   minus its decimal logarithm.
