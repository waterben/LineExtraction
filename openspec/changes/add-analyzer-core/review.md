# Review

## 2026-12-26 -- fresh-context reviewer (task loop) -- b3b776a.. -- WP-004 A front end talks to the session

- `fix`, medium, `libs/imgproc/python`: no test mapped more than one block of rows. One does.
- `fix`, low, `python/lsfm_analyzer/protocol.py`: an interrupt could leave a ticket in the queue and block the handler, and an interrupted newer detection still replaced the older one. Both fixed.
- `fix`, low, same file: an error text quoted the request's value without a limit. It is cut at 500 characters.
- `fix`, low, `python/lsfm_analyzer/README.md`: the pixel limit was stated too strongly, and the speed section did not say which layer misses the target. Fixed.

## 2026-12-26 -- fresh-context reviewer (task loop) -- 6dc2862.. -- WP-003 A result is inspected

- `fix`, low, `libs/imgproc/python/src/filter_binding.cpp`: the scaling to 8 bit works in single precision, so a very large or very small range did not reach 255. It is scaled in double first.
- `fix`, low: the black `pmap` and `spmap` layers of `LsdBurns` were named only in the change folder. They are on the backlog.

## 2026-12-26 -- fresh-context reviewer (task loop) -- aee4e57.. -- WP-002 A session is tuned

- `fix`, high, `python/lsfm_analyzer/session.py`: values inside the first table of bounds still crashed a detection: a minimum of 65536 pixels, segments of one pixel on `LsdCC`, a huge number of partitions and a coarse Hough step on a small image. The bounds are tighter now.
- `fix`, high, `python/lsfm_analyzer/tests/test_session.py`: no test ran a detection at the edges of the table. One does, in a process of its own.
- `fix`, medium: the library never reads the `angle_th` of `LsdFBW` that is set after construction. It is on the backlog already and named in the task's outcome.
- `fix`, low: the outcome, the backlog entry and D-001 did not reflect the bounds, and the new tests sat below the main block. Fixed.

## 2026-12-26 -- fresh-context reviewer (task loop) -- 6b7b867005ca4f95ce768429f4cd5159c188a39f.. -- WP-001 A session detects lines

- `fix`, high, `python/lsfm_analyzer/session.py`: from a width of 32767 four detectors access memory out of bounds, because they keep row offsets in 16 bit. A detection refuses such an image now; the library defect is on the backlog, together with the one on sides of 1 pixel.
- `fix`, medium, same file: `LsdFBW` wrote the size derived from the first image into its parameter, which then held for later images. The session sets it back.
- `fix`, low, `python/lsfm_analyzer/tests/test_session.py`: the test of the smallest image used flat images only. A textured case was added.
