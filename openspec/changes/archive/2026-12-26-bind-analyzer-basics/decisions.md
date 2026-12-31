# Decisions

## D-001 -- 2026-12-26 -- 1.4 A detector written in Python still works through the base class -- accepted

What: the task is removed, the proposal says that Python classes cannot be derived from `LsdBase` or `LdBase`, and the missing constructor is a backlog item.
Why: the task assumed that such a class works today. Creating one raises `TypeError: No constructor defined!`, because neither binding offers a constructor, so there was no behavior to keep. Adding constructors would be new public surface that the web version does not need.
Reviewed: 2026-12-26 -- Ben chose "Leave it out, keep it on the backlog" on the question "Leave out detectors written in Python, which never worked, from this step?"
