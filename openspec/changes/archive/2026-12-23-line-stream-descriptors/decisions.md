# Decisions

## D-001 -- 2026-12-23 -- proposal -- defaulted
What: a frame detected on the CPU has its descriptors from a `SwitchedLbd` with the stream's policy, so they may be computed on the device; the result names the backend of the descriptors apart from that of the detection.
Why: should both stages of a frame always run on the same backend? Small frames are detected faster on the CPU, but the descriptors of even 50 lines are faster on the device, so one choice for both would make small frames slow.

## D-002 -- 2026-12-23 -- proposal -- defaulted
What: the descriptors come from the gradient of the detection, the Sobel kernel of `grad_kernel_size` taps, and no other gradient can be chosen.
Why: should the caller choose the gradient the descriptors read? It is the one that is on the device already; another one would cost its own filter pass, and nobody asked for it.

## D-003 -- 2026-12-23 -- proposal -- defaulted
What: the descriptors are returned in host memory.
Why: should they stay on the device for a matcher? No header of `lib_gpu` names a CUDA type, `SwitchedMatcher` takes host matrices, and the upload of 2500 descriptors is 0.7 MB. It is worth revisiting once the matching of two frames is measured.
