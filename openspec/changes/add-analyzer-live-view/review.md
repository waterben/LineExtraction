# Review

## 2026-12-28 -- fresh-context reviewer (task loop) -- ce08bd5.. -- WP-001..WP-003, one review of the whole branch

The reviewer ran on claude-sonnet-5-6, not the recommended opus.

- fix: a widget refused by its constructor printed a traceback when collected.
- fix: an installed tool under a built-in tool's name was left out without a
  log line.
- fix: what a listener changed during a request was not told to the page that
  asked. A `Change` now says `from_listener`.
- fix: a script's change during a match could make the page export other lines
  than the matched ones. `match_ground_truth` answers the lines it matched.
- fix: two comments described the behavior before this change.
- fix: ending one subscription twice could end another of the same listener.
