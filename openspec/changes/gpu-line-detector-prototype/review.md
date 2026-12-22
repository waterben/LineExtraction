# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- 03e11f1.. -- WP-001 The parallel detector's rules, as a reference on the CPU

- **fix (low)** `libs/gpu/src/line_rules.hpp`: the comment promised equal rounding on every host, while a host compiler may fuse a multiply and an add where the target has it. Fixed: the comment names the condition.
- **fix (low)** `libs/gpu/include/gpu/detail/line_chains.hpp`: `link_chains` did not say that corners are removed and short or weak chains dropped. Fixed.
- **fix (low)** the same header: the throw for another kernel size was not documented. Fixed.
- **fix (trivial)** missing direct includes in the header and the test. Fixed.
- Not a finding, taken up: no hand-built case cut a cycle inside a run of corners. One does now.

No `decide` finding. Checked and found right: the links do not depend on the order of the pixels, two pixels never claim each other, the points that stay touch each other, no overflow up to 32767 pixels a side, no read outside the maps, the split against `LsdCC::splitSeg` and the fit against `EigenFit`.

## 2026-12-22 -- fresh-context reviewer (task loop) -- a2da894.. -- WP-002 Its accuracy against `LsdCC`, measured before any kernel exists

- **fix** `libs/gpu/src/line_chains.cpp`: the reference had been widened to a Sobel kernel of 7 taps, whose products overflow in the suppression. Fixed: 3 or 5 taps again, and the comparison runs both detectors with 5 on the two images concerned (D-006); the adaptive rows are measured again.
- **fix** `evaluation/performance/README.md`: one cause was given for segments without a counterpart, which the table contradicts. Fixed.
- **fix** the same section: "find the drawn segments slightly better" was wrong, since the recall is lower. Fixed.
- **fix (minor)** the same section: the gap search was given by its upper limit. Fixed: 2 or 3 pixels, as the profile sets on these images; the matching is described.

No `decide` finding. Checked and found right: the matching, the pooling, the option names, using one detector twice, the arithmetic of the table.
