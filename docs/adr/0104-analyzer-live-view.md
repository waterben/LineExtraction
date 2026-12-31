# ADR 0104: The analyzer's front ends follow a session that reports its changes

Status: Accepted
Date: 2026-12-28

## Context

The web app is to be the main front end of the Python tools, so it has to show
what a running script does, and give the script back what a person does on it.
The web server made a session of its own for every connection, and a notebook
view learned of a change from Python only when it was told to read anew. A
session did no locking, so only one request handler could use it.

Options considered:

- **Always share the script's session.** A server started to look at pictures
  would then expose whatever a script holds, to whoever has its token.
- **The page asks for the revision again and again.** It costs requests while
  nothing happens, and shows a change late.
- **One request handler for all connections.** One page's detection would
  supersede another's.
- **The session reports and locks, and a server shares one only when handed
  it.** Every host follows the same way, and the default stays as it was.

## Decision

A session holds a reentrant lock that every public call takes, counts a revision
and tells its subscribers what a call has changed. A front end learns of changes
from that report alone. A web server shares a session only when the code that
starts it hands one over; no request and no command-line option does. It then
sends every connection but the one that made a change a header without `id` and
without buffers. A view that follows reads the session and never changes it on
its own. The behavior is specified in
[the live view spec](../../openspec/specs/analyzer-live-view/spec.md).

## Consequences

- A notebook view and a page follow a script without being told to.
- What a front end saves or computes from the session has to be the session's,
  or a script cannot do the same.
- A long call, such as a detection, holds up every other use of the session.
- State of a view, such as the selected line, is not part of the session, so a
  page does not share it.
- A server for several people or for a network still needs a new decision.
