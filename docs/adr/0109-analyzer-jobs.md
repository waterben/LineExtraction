# ADR 0109: Long work of the analyzer runs as a job that front ends poll

Status: Accepted
Date: 2026-12-28

## Context

Under [ADR 0100](0100-analyzer-request-interface.md) a front end asks and the
session answers, one request at a time, and a request holds the session's lock.
A comparison of detectors and a parameter search take seconds to minutes. Run as
a request, either would stop every other request and the live view until it
ends, show no progress and could not be cancelled.

Options considered:

- **The host sends progress on its own**, as messages nobody asked for. The web
  server's socket and the widget's channel would both need a second kind of
  message, and every other transport of the page would have to add it.
- **Each step of the work is a request** that the front end issues in a loop.
  It needs nothing new in a host, but the work stops when the page does not ask,
  and every front end repeats the loop's logic.
- **The work runs on a thread of the host, on forks of the session**, and the
  front end asks for its progress with requests.

## Decision

Long work runs as a job: a request checks what it is given, forks the session,
starts a thread and returns. Further requests ask for the job's progress and
results or end it. A request handler holds one job, and closing it ends the job.
The requests are described in the
[package's README](../../python/lsfm_analyzer/README.md#jobs) and specified in
[the core spec](../../openspec/specs/analyzer-core/spec.md).

This widens ADR 0100: requests and answers keep their form, and a host needs no
new kind of message.

## Consequences

- Every transport that carries requests carries jobs; the page polls a few times
  a second while one runs.
- A job reads what the session had when it started. Its results can be of an
  image or settings that have changed since, and the answers say when the image
  has.
- A job shares the processor with requests, so a detection takes longer while
  one runs.
- A detection that runs is not stopped, so cancelling takes effect after it.
- Further long work, such as matching, is another kind of job, not a longer
  request.
