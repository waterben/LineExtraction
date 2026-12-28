# ADR 0110: The page reaches a pair through the session's connection, a side per request

Status: Accepted
Date: 2026-12-28

## Context

A pair of pictures is two sessions and what lies between them
([ADR 0108](0108-analyzer-stereo-pair.md)). The page and the notebook views
need both sessions, with everything a single picture can do, and the matches and
3D lines.

Options considered:

- **A connection per picture and one for the pair.** The server would have to
  know which three connections belong together.
- **Operations of the pair with names of their own for each picture**, such as
  `detect_left`. Every operation would exist three times, and a part made for
  one picture could not show a side of a pair.
- **One connection, and a side in the request.** An operation on one picture
  stays what it is and names its picture.

## Decision

A request on one picture takes an optional `side`, `left` or `right`, and the
operations on both pictures take none. A notice of a change carries the `side`
it is about, or says that it is about what lies between. On the page, a
`PairLink` holds a `SessionLink` for each side, whose transport adds the side to
every request and passes on that side's notices only, so that every part made
for one session works on a side unchanged. The pair's page is a page of its own,
`/pair`, made of elements.

A connection that is not handed a pair gets one at its first request that needs
it, apart from its session.

## Consequences

- A new operation on one picture works on a side of a pair without more.
- A new part of one picture needs only the `side` attribute to show a side.
- The page of one picture and the pair's page are two pages; on a connection of
  its own, a picture loaded in one is not in the other.
