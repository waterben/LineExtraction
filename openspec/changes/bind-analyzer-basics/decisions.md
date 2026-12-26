# Decisions

## D-001 -- 2026-12-26 -- 1.4 A detector written in Python still works through the base class -- open

What: the task is removed, the proposal says that Python classes cannot be derived from `LsdBase` or `LdBase`, and the missing constructor is a backlog item.
Why: the task assumed that such a class works today. Creating one raises `TypeError: No constructor defined!`, because neither binding offers a constructor, so there was no behavior to keep. Adding constructors would be new public surface that the web version does not need.
