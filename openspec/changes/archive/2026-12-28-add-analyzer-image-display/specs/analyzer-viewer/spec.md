## ADDED Requirements

### Requirement: How the image is drawn is chosen
The front end SHALL let a person hide the image, smooth it, draw it in its colors where it has any, draw it or a layer through a color map, and choose the color of the gradient arrows. These choices SHALL NOT start a detection.

#### Scenario: An image in color
- **WHEN** a person ticks `in color` on an image with colors
- **THEN** the image is drawn in its colors, with the preprocessing applied

#### Scenario: An image without colors
- **WHEN** the image has no colors
- **THEN** `in color` is disabled

#### Scenario: A color map
- **WHEN** a person chooses a color map
- **THEN** the image or the shown layer is drawn through it, and nothing is asked of the session

#### Scenario: The image is hidden
- **WHEN** a person unticks `image`
- **THEN** the lines stay, on the background

#### Scenario: The image is smoothed
- **WHEN** a person ticks `smooth` while zoomed in
- **THEN** neighboring pixels blend

#### Scenario: Another arrow color
- **WHEN** a person chooses another arrow color
- **THEN** the arrows are drawn in it

### Requirement: The view goes to the image or a line
The front end SHALL bring on request the whole image or the selected line into the view.

#### Scenario: To a line and back
- **WHEN** a person selects a line, zooms to it and then fits the image
- **THEN** the line is in the middle of the view, and afterwards the image is fitted again
