# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- e5f557e..546c2df -- WP-001 and WP-002

No defect in the product code; five `fix` findings, all fixed, none needs a
person. The run on a GTX 1060 failed at the first one as well.

- `fix`, high: the case for the kernel's reach used 5 taps on a 3-pixel-wide
  image with an empty cause, so it checked nothing without a device and failed
  with one. It uses 7 taps now and expects the reason.
- `fix`, medium: every device case set the policy per image, which drops the
  device state, so no two images shared it. The policy is set once per source
  now; `EqualsTheCpuSourceWhileTheKernelChanges` switches 3, 5 and 3 taps, and
  `EqualsTheCpuSourceForAGaussian` adds the Gaussian.
- `fix`, medium: the Sobel 7 case ran the CPU suppression on a full-contrast
  image, where its `int` products overflow. The image is dark enough now.
- `fix`, low: `policy` and the lazy getters can throw `cv::Exception` when the
  device fails during a download; the header did not say so.
- `fix`, low: `device_support.cpp` and `device_derivatives.cpp` were missing from
  the task's `Change:` line and the proposal's Impact.

Found while fixing: a Gaussian of 7 taps at `grad_scale` 100 can respond with
55 080 and stays on the CPU; the README says so.
