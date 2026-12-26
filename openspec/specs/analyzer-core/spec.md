# analyzer-core Specification

## Purpose
The state of one Line Analyzer session without any user interface, and the
requests a front end sends to it.

## Requirements

### Requirement: A session needs no web framework
The package SHALL import and run with `numpy`, `Pillow` and the `lsfm` bindings alone, and SHALL NOT import `le_lsd_contrib`.

#### Scenario: A script analyzes an image
- **WHEN** a script creates a session, loads an image and detects
- **THEN** it receives the lines, and no web framework and no contrib module has been imported

### Requirement: An image is loaded and prepared
A session SHALL accept an image as an 8-bit array or as the bytes of an image file, SHALL turn a color image into gray values, and SHALL apply scale, noise and Gaussian blur as set, always starting from the loaded image.

#### Scenario: A color file is loaded
- **WHEN** the bytes of a color PNG are loaded
- **THEN** the session's image is its 8-bit gray version of the same size

#### Scenario: Preprocessing is changed twice
- **WHEN** blur is set and then set back to zero
- **THEN** the prepared image equals the loaded gray image

#### Scenario: The input is no image
- **WHEN** bytes that no decoder reads, or an array of another shape or type, are loaded
- **THEN** the session reports an error and keeps the image it had

### Requirement: Every line of a detection arrives in one array
A session SHALL offer the detectors `LsdBurns`, `LsdCC`, `LsdCP`, `LsdEL`, `LsdEP`, `LsdFBW` and `LsdHoughP`, and a detection SHALL return all lines as one `(n, 6)` array that no later call changes.

#### Scenario: A second detection follows
- **WHEN** an array of lines is kept and another detection runs on another image
- **THEN** the kept array is unchanged

### Requirement: Parameters are described and set
A session SHALL list each parameter of the chosen detector with its name, type, value and description, and SHALL reject an unknown name or a value of another type without changing any parameter. A value on which the detector would crash or not return SHALL be rejected the same way.

#### Scenario: A parameter is set
- **WHEN** a listed parameter is set to a value of its type
- **THEN** the next list shows that value and the next detection uses it

#### Scenario: A value that would crash the detector is set
- **WHEN** a negative split distance is set
- **THEN** an error names the parameter and all values are as before

#### Scenario: A wrong value is set
- **WHEN** an unknown name or a text for a number is set
- **THEN** an error names the parameter and all values are as before

### Requirement: Presets are applied
A session SHALL apply the `fast`, `balanced` and `accurate` presets of the chosen detector from the repository's preset file.

#### Scenario: A preset is applied
- **WHEN** the `balanced` preset of a detector is applied
- **THEN** each parameter the preset names has the preset's value

### Requirement: Image layers are computed when asked for
A session SHALL list the layers of the chosen detector and SHALL compute a layer only when it is asked for: as 8 bit for display with the range it was mapped from, or as the exact value at one pixel.

#### Scenario: A layer is shown
- **WHEN** a layer is asked for after a detection
- **THEN** the answer is an 8-bit array of the layer's size whose 0 and 255 stand for the returned lowest and highest value

#### Scenario: A value is read
- **WHEN** the value at a pixel is asked for
- **THEN** it equals the layer's value there, and a pixel outside the image is an error

### Requirement: The profile of a line is sampled
A session SHALL return mean and standard deviation of the prepared image or of a layer along a detected line for a list of sideways offsets.

#### Scenario: A profile across a step edge
- **WHEN** the profile across the line of a step edge is asked for
- **THEN** the means on the two sides are the two gray values

### Requirement: Requests are answered with a header and buffers
The request interface SHALL take a JSON-compatible header and a list of binary buffers, SHALL answer with the same two, and SHALL answer a faulty request with an error message while the session stays usable.

#### Scenario: A detection over the interface
- **WHEN** an image is sent as a buffer and a detection is requested
- **THEN** the answer's header gives the line count and its buffer holds the lines' numbers

#### Scenario: A faulty request
- **WHEN** a request names no known operation or lacks a needed field
- **THEN** the answer says what is wrong and the next request is answered as usual

### Requirement: One request at a time, and the newest detection wins
A session SHALL handle one request at a time, and SHALL answer a detection request that waited while a newer detection request arrived as superseded, without running it.

#### Scenario: Three detections arrive while one runs
- **WHEN** further detection requests arrive during a detection
- **THEN** only the newest of the waiting ones runs, and the others are answered as superseded
