# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- 8f5c241..3a82be2 -- WP-001 and WP-002

No defect in the product code; seven `fix` findings, none needs a person. Six are
fixed, one is recorded.

- `fix`, medium: a scenario said that both hysteresis maps contain a whole winding
  edge. The binary map stops at direction 0. The spec says so now.
- `fix`, low-medium: a device that fails after `process` was hidden behind the CPU
  in the device cases. Each case now has a warner of its own and expects it silent.
- `fix`, low: 4096 bins, the most the device takes, were never compared.
- `fix`, low: header and README did not say that `threshold` and `magnitudeMax`
  throw where the magnitude cannot be downloaded either.
- `fix`, low: the README's estimator gave the maximum no bin, and a flat image no
  finite scale. It uses the maximum plus 1.
- `fix`, low: linking adds the linked map to the device memory; the proposal said
  nothing is added. The two maps share one buffer now.
- `fix`, low, recorded: no test makes a device fail between `process` and one of
  the four functions. That branch of `EdgeStage` is checked by reading only.
