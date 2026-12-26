# Proposal

## Why

A web version of the Line Analyzer, usable in Jupyter and inside other tools,
runs its line detection through the Python bindings. It has to be as fast as
the Qt application or faster. Both run the same detector code, so what counts is
the conversion around it. A prototype on optimized bindings showed what they
lack for its first version, which detects lines, tunes parameters and inspects
the result. The times are for `LsdEL_f64` on a 2.2 MP image with 40,509 lines,
which it detects in about 45 ms:

- `detect` keeps Python's global lock. It stops every other Python thread for
  its whole duration, so a server cannot answer anyone meanwhile.
- A parameter value does not tell its type, and its description is lost, so a
  parameter form cannot be built from `values()`.
- Lines arrive one Python object at a time. Copying them into an array takes
  54 ms, longer than the detection. Filled in C++, the array takes 0.5 ms or
  less.
- Reading any image layer of `LsdEL`, `LsdEP` or `LsdHoughP` for the first time
  computes the gradient direction, whether it is asked for or not. That adds
  about 40 ms to showing the magnitude, and it holds the lock.
- `LsdEL` and `LsdEP` offer no map of their edge segments, and the mean along a
  line, which the profile plot shows, has no binding.

## What Changes

- `le_lsd`: `detect` of the seven detectors releases the global lock.
- `lsd/*.hpp`: the shared tables behind `imageDataDescriptor()` are built once,
  in a way that two threads may enter. Today the first two callers can fill
  such a table at the same time.
- `le_imgproc`: `Value.type_name` and `Value.value` (a plain Python `int`,
  `float`, `bool` or `str`), and `ValueManager.descriptions()`, a dict of
  parameter name to description.
- `le_lsd`: `line_segments_array()` on every detector returns an `(n, 6)` array
  with `x1, y1, x2, y2, normal_x, normal_y` per line.
- `lsd/*.hpp`: `imageData(name)` computes only the layer it is asked for.
  `image_data_by_name` in `le_lsd` uses it, and releases the global lock while a
  layer is computed.
- `edge/segment_map.hpp`: a function that labels each pixel with the index of
  its edge segment. `LsdEL` and `LsdEP` offer it as `segment_map()`, and
  `LsdEP` and `LsdCP` offer `pattern_map()`.
- `le_geometry`: `line_profile(image, segment, offsets, step=1.0)` returns the
  mean and the standard deviation along the segment, shifted sideways by each
  offset. It wraps `lsfm::Mean` with linear interpolation.

Nothing existing is renamed or removed.

Non-goals: the web app itself; the 18 detector variants the bindings lack; the
NFA filter; other interpolations for the profile; the Qt application, which
keeps its own code for these maps.

## Question

Do these additions let a Python program serve the analyzer without workarounds?
The answer counts as yes when

- another Python thread keeps running while `detect` works on a 2 MP image;
- two threads, each with its own detector, find the same lines as one thread
  does, and ThreadSanitizer reports nothing;
- for the same detection, `line_segments_array()` equals the values read from
  `line_segments()` one by one, and takes less than a tenth of the detection's
  time at 40,000 lines;
- reading the magnitude after a detection leaves the direction uncomputed;
- `line_profile` gives the known mean and deviation of a synthetic image.

## Impact

- Code: `libs/lsd/include/lsd/`, `libs/lsd/python/`, `libs/lsd/tests/`,
  `libs/edge/include/edge/`, `libs/edge/tests/`, `libs/imgproc/python/`,
  `libs/geometry/python/`.
- No new dependency. The `lsfm` wheel gains functions and stays MIT.
- The headers and bindings also exist on the `cuda` branch, which takes the
  changes with its next merge of `main`.
- Documents made stale: `libs/lsd/python/README.md`,
  `libs/imgproc/python/README.md`, `libs/geometry/python/README.md`,
  `libs/edge/README.md`. Some parameter names they give do not exist and are
  corrected: `cc_min_pixels` and `cc_err_dist` in `libs/lsd/python/README.md`;
  `nfa_log_eps`, `split_min_len`, `edge_pat_tol` and `burns_partitions` in the
  detectors' docstrings.
- Lister terms: `end_points`, `image_data`, `get_value`, `segment_map`,
  `line_segments`

## Decisions

- The lock is released inside the binding of `detect`, not by the caller, so
  every Python program profits. The image conversion before and after it runs
  under the lock.
- One detector serves one thread at a time, and the README says so. Calls on
  the same detector were serialized by the lock and no longer are. A mutex per
  detector would not help: `line_segments()` and `image_data()` return views
  that the next `detect` overwrites, so a caller has to coordinate anyway.
- `LsdFGioi` and `LsdEDLZ` in `le_lsd_contrib` keep the lock. They wrap foreign
  C code that nobody checked for shared state.
- Python classes cannot be derived from `LsdBase` or `LdBase`: the bindings offer
  no constructor, before this change as after it. Adding one is not part of it.
- `line_segments_array()` carries the normal, because it cannot be derived from
  the endpoints: a line may run against its normal's usual side.
- `imageData(name)` becomes virtual, and the detectors that compute a layer late
  answer it themselves. `imageData()` still returns every layer, in the same
  order.
- A layer stays a view of the detector's memory. Copying 8.6 MB takes 1.4 ms,
  and the caller knows whether the next `detect` may come first.
- No helper scales a layer to 8 bit for display. NumPy does it in 4 ms at
  2.2 MP.
- `segment_map()` is a method and not another `image_data` layer. The list of
  layers and its order stay as they are for existing callers.
- Pixels outside every segment are -1 in both maps, as in the Qt application.
- `line_profile` lives in `le_geometry`, which already binds `LineSegment` and
  uses `lsfm::Mean` for the line optimizer. An offset at which the line leaves
  the image gives NaN, so that a plot shows a gap and not a zero.
- Profile balanced: releasing the lock needs a careful hand; the other tasks
  are simple.
