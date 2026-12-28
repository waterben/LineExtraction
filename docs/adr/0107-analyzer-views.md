# ADR 0107: The analyzer's parts are elements that share one link to a session

Status: Accepted
Date: 2026-12-28

## Context

The web app is the main front end of the Python tools, and single parts of it,
such as the quality surface, are to be usable in a page of one's own and in a
notebook. The page was one script that only showed as a whole.

Options considered:

- **One element with options that hide the other parts.** A page could not put
  the parts where it wants them, and each would load the whole page.
- **Parts that talk to each other.** Every new part would have to know the
  others.
- **Parts that share a link to a session.** Each part reads from the link and
  tells it what a person does; parts know only the link.

## Decision

A part is an HTML element, or the same code rendered by a notebook widget, that
draws into a shadow root of its own. Parts of one session share a
`SessionLink`, which holds the data they show and the view state that links
them: the selected line, the layer shown, the position of the cross-section and
what an evaluation draws over the picture. A part that changes the session asks
through the link, which sends one change after another and reads once after
each. A link also holds numbers that are handed to it, without a transport, so
that a part needs no session. No part talks to another one.

The full page keeps its own state and uses the same drawing code as the parts.

## Consequences

- A new part subscribes to a link and needs no change of the others.
- What the full page and the parts draw stays the same code, but how the full
  page reads its session does not come from the link.
- Parts of one notebook widget each have a session link of their own; Python
  links their selections, the mark of a cross-section and what an evaluation
  draws.
