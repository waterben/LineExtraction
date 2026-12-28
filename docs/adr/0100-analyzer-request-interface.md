# ADR 0100: Every front end of the analyzer talks to it in headers and buffers

Status: Accepted; extended by [ADR 0104](0104-analyzer-live-view.md) and [ADR 0107](0107-analyzer-jobs.md)
Date: 2026-12-26

## Context

The Line Analyzer is to run in a notebook widget, inside other web pages and on
a page of its own, from one front end and one Python core
(`python/lsfm_analyzer`). Those hosts carry messages in different ways, and
the core is not to depend on any of them. A result can be large: tens of
thousands of lines and layers of the image's size, and showing it has to stay
close to the time of the detection itself.

Options considered:

- **Each host calls the `Session` methods itself.** Every adapter would repeat
  the checks, the conversions and the ordering of requests, and they would
  drift apart.
- **A web framework's routes, or JSON alone.** The core would depend on the
  framework, or every array would become text and be copied several times.
- **A header and binary buffers.** A notebook widget and a WebSocket can both
  carry them, and an array's bytes pass through without conversion.

## Decision

A host reaches a session only through `RequestHandler.handle(header, buffers)`,
which answers with a header and buffers. The header is JSON-compatible; arrays
travel as buffers in C order and little-endian, described in the header by
name, dtype and shape. An image arrives as bytes or pixels, never as a file
path. A faulty request is answered with an error, not raised.

The handler runs one request at a time, in the order of the `handle` calls, and
answers a detection that still waits when a newer one arrives as superseded,
whatever lies between the two. The package README lists the operations.

## Consequences

- An adapter only moves headers and buffers. A new operation is added once, in
  the core, and every host has it.
- A front end has to match answers to requests itself, by `id`, and to expect
  `superseded` for a detection it sent.
- An adapter that wants detections superseded has to call `handle` while an
  earlier call still runs, from another thread, and to keep the order of the
  calls the order it received the requests in.
- Changing a field or an operation changes the contract of every front end.
