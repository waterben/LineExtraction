## ADDED Requirements

### Requirement: A view shows the profile of a line
The script of the front end SHALL define the element `lsfm-profile`, and
`lsfm_analyzer.views` SHALL provide `ProfileView`. It SHALL show mean and
deviation across the selected line of its session, and in full also the values
along the line and the cross-section at one position, which the views of the
lines SHALL mark. It SHALL also show numbers that are handed to it, without a
session.

#### Scenario: The profile follows the selection
- **WHEN** a line is clicked in the view of the lines beside a profile view
- **THEN** the profile view shows the mean that `Session.profile` gives for it

#### Scenario: The full profile marks its place
- **WHEN** the full profile is asked for
- **THEN** the values along the line are drawn, the view of the lines marks the
  cross-section, and moving its position states another value

#### Scenario: Numbers of one's own
- **WHEN** offsets, mean and deviation are handed to a profile view
- **THEN** it draws them and sends no request

#### Scenario: In a notebook
- **WHEN** a `ProfileView` follows a `LineView` and the full profile is shown
- **THEN** the mark of the cross-section is the same in both
