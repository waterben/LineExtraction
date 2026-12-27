# Spec Delta

## ADDED Requirements

### Requirement: The lines before a step are kept
A session SHALL answer the lines as they were before the last step, and none
where there is no step.

#### Scenario: After a filter
- **WHEN** a filter removed lines
- **THEN** the lines before the last step are the unfiltered ones

### Requirement: Tool steps are repeated
After a new detection, a session SHALL offer to run again, in order, the tool
steps of the dropped history that named no line, and SHALL run them as steps.
A tool that fails SHALL stop the repetition with its message and keep the steps
already made.

#### Scenario: A detection with other settings
- **WHEN** lines were joined and filtered, the detection runs again and the
  steps are repeated
- **THEN** the new lines are joined and filtered, as two steps

#### Scenario: A moved line
- **WHEN** a line was moved and the detection runs again
- **THEN** the move is not among the steps to repeat
