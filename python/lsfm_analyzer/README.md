# lsfm_analyzer

The state of one Line Analyzer session -- image, preprocessing, detector,
parameters, presets, lines and layers -- and a request interface that any front
end can build on. It needs `numpy`, `Pillow` and the `lsfm` bindings alone: no
web framework, no GUI and no contrib module.

## Usage

Under Bazel, depend on `//python/lsfm_analyzer`. In a checkout, build the
bindings once and put `python/` on the path:

```bash
python3 -m tools.ci.targets run bindings-env
PYTHONPATH=python uv run python
```

A script uses the session directly:

```python
from pathlib import Path

from lsfm_analyzer import Session

session = Session("LsdCC")
session.load_image(Path("resources/windmill.jpg").read_bytes())
session.apply_preset("balanced")
session.set_parameters({"edge_min_pixels": 20})
lines = session.detect()  # (n, 6): x1, y1, x2, y2, normal_x, normal_y
shown = session.layer_image("mag")  # 8 bit, shown.lowest to shown.highest
value = session.layer_value("mag", 10, 20)  # the exact value at x, y
mean, deviation = session.profile(0, [-2, 0, 2], layer="mag")
```

A faulty call raises `AnalyzerError` and leaves the session as it was, except
that a detection which fails inside the detector leaves no lines. Every array the
session hands out is a copy of its own.

## Requests

A host that cannot call Python objects, such as a notebook widget or a
WebSocket server, talks to the session through a `RequestHandler`:

```python
from lsfm_analyzer import RequestHandler, Session

handler = RequestHandler(Session())
header, buffers = handler.handle({"op": "load_image"}, [image_file_bytes])
header, buffers = handler.handle({"op": "detect", "layers": ["mag"], "id": 1})
```

A request and its answer are a header and a list of buffers. The header is a
dict that JSON can write; the handler does not parse or write JSON itself. A
buffer is a bytes-like object. An array in a buffer lies in C order, its numbers
**little-endian**.

A request's header holds `op`, the operation's fields and, optionally, `id`, a
text or a whole number up to 2^53, which the answer repeats. A field the
operation does not have is an error, and so is a wrong number of buffers.

An answer's header holds `status` and `arrays`:

| `status` | Meaning |
| --- | --- |
| `"ok"` | Done. The operation's fields are beside it. |
| `"error"` | Nothing was done as asked; `error` says why. |
| `"superseded"` | A detection that a newer one replaced; it did not run. |

`arrays[i]` describes `buffers[i]` with `name`, `dtype` (a NumPy name such as
`uint8` or `float64`) and `shape`. A layer has `lowest` and `highest` too, the
values that 0 and 255 stand for.

A number that JSON cannot write is the text `"NaN"`, `"Infinity"` or
`"-Infinity"` in a header. In a buffer it is the number itself: lines and
profiles can hold NaN.

### Operations

| `op` | Fields (optional in brackets) | Answer |
| --- | --- | --- |
| `load_image` | [`array`]; one buffer | |
| `image` | | array `image` |
| `prepared_image` | | array `prepared_image` |
| `preprocessing` | | `preprocessing`: `scale`, `noise`, `blur` |
| `set_preprocessing` | [`scale`], [`noise`], [`blur`] | `preprocessing` |
| `detector` | | `detector`, `detectors`, `presets` |
| `set_detector` | `detector` | `detector` |
| `parameters` | | `parameters`: `name`, `type`, `value`, `description` each |
| `set_parameters` | `values`, a dict by name | `parameters` |
| `apply_preset` | `preset` | `parameters` |
| `detect` | [`layers`], a list of layer names | `lines`, the count; array `lines`, then one per layer |
| `lines` | | `lines`, the count or null; array `lines` if there are any |
| `layers` | | `layers`: `name`, `description` each |
| `layer_image` | `layer` | one array of that name |
| `layer_value` | `layer`, `x`, `y` | `value` |
| `profile` | `line`, `offsets`, [`layer`] | arrays `mean`, `deviation` |

`load_image` takes an image as its one buffer, never as a path:

- the content of a BMP, GIF, JPEG, PNG, PPM, TIFF or WEBP file, with 8 bit per
  channel, when the request has no `array` field;
- raw pixels, with `"array": {"dtype": "uint8", "shape": [h, w]}` for gray
  values or `[h, w, 3]` for color in **RGB** order.

A color image becomes gray.

The `lines` array has the shape `(n, 6)`: `x1`, `y1`, `x2`, `y2`, `normal_x`,
`normal_y` in pixels of the prepared image. A front end that shows a layer
together with the lines names it in `detect`, so that both belong to the same
detection.

## Threading

A `Session` does no locking. A `RequestHandler` runs one request at a time, so
`handle` may be called from several threads, as long as they use the session
through that one handler.

- Requests run in the order of the `handle` calls.
- A `detect` that is still waiting when a newer `detect` arrives is answered as
  superseded. This holds also when other requests lie between the two: they run
  in their order, and the newer detection sees every change they made. A read
  among them, such as `lines` or `layer_image`, then sees the state without the
  older detection, which is an error or "no lines" where a change had dropped
  them.
- A detection that runs is not stopped; the detectors offer no way to.
- A `detect` that is faulty in itself, such as one with an unknown field,
  replaces none. One that names a layer the chosen detector lacks does, and is
  then answered with an error: which layers there are is known only at its turn.

Nothing is superseded unless requests wait: a host that calls `handle` from one
thread only runs every detection. A host that hands requests to other threads
decides their order by the order of its `handle` calls, so it must not let two
of them race.

## Limits

- A detection takes an image with sides of at least 3 pixels and a width of at
  most 32766. A scaled image is
  held to Pillow's pixel limit, an image file to twice that, raw pixels to none.
- A parameter value on which a detector would crash or not return is refused.
- A file's EXIF orientation is not applied.
- Added noise cannot be seeded.
- The `dir` layer of `LsdEL`, `LsdEP` and `LsdHoughP` and `th_dir` of `LsdFBW`
  cost tens of milliseconds at 2 megapixels, several times what `mag` costs.

## Speed

At 2 megapixels, the lines and one layer should add at most a fifth to the bare
detection. The benchmark measures it for `mag`, comparing `detect` of the
`le_lsd` detector with a `detect` request on an optimized build:

```bash
bazel run --config=release //python/lsfm_analyzer:benchmark
```

`mag` meets the target. The `dir` layer of `LsdEL` and `LsdEP` does not.

## Tests

```bash
bazel test //python/lsfm_analyzer:all
```
