# Spec Delta

## ADDED Requirements

### Requirement: A change is compared with before
The front end SHALL draw, on request, the lines as they were before the last
step under the current ones, in another color.

#### Scenario: A filter is checked
- **WHEN** a person filters lines and asks to see before
- **THEN** the removed lines are drawn in the other color

### Requirement: Built-in tools and repeating are offered
The front end SHALL show the built-in optimizers and the filter with their
values beside the lines, and after a new detection SHALL offer to repeat the
earlier tool steps.

#### Scenario: Steps are repeated
- **WHEN** a person changes a parameter after running a tool and asks to repeat
- **THEN** the tool runs on the new lines, a step is listed and the offer is gone
