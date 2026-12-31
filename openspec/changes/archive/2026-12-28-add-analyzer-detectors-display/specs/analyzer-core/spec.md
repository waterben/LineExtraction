## MODIFIED Requirements

### Requirement: A session needs no web framework
The package SHALL import and run with `numpy`, `Pillow` and the `lsfm` bindings alone, and SHALL NOT import a contrib module.

#### Scenario: A script analyzes an image
- **WHEN** a script creates a session, loads an image and detects
- **THEN** it receives the lines, and no web framework and no contrib module has been imported

### Requirement: An image is loaded and prepared
A session SHALL accept an image as an 8-bit array or as the bytes of an image file, SHALL turn a color image into gray values, keeping its colors for the detectors that read color, and SHALL apply scale, noise and Gaussian blur as set, always starting from the loaded image.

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
A session SHALL offer the detectors `LsdBurns`, `LsdCC`, `LsdCP`, `LsdEL`, `LsdEP`, `LsdFBW`, `LsdHoughP`, `LsdED`, `LsdES`, `LsdHough` and the `LsdEL` variants `QFSt Odd`, `SQ Odd`, `SQF Odd`, `SQLGF Odd`, `QFSt Even`, `SQ Even`, `SQF Even`, `SQLGF Even`, `PCLG`, `PCSQ`, `PCLSq`, `PCLSqf`, `RMG` and `RCMG`, and a detection SHALL return all lines as one `(n, 6)` array that no later call changes.

#### Scenario: A second detection follows
- **WHEN** an array of lines is kept and another detection runs on another image
- **THEN** the kept array is unchanged

#### Scenario: Every built-in detector runs
- **WHEN** each built-in detector detects on a color image of a drawn square
- **THEN** each returns an array of shape `(n, 6)` with lines on the square's sides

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

#### Scenario: A detector would not return
- **WHEN** a phase congruency detector is given 100000 scales
- **THEN** an error names the parameter and all values are as before

## ADDED Requirements

### Requirement: Detectors are added to a session
A session SHALL take a further detector by a name and a factory, and SHALL offer it like a built-in one, with its parameters and, where the preset file and the profiles know its name, its presets and profile. It SHALL refuse the name of a built-in detector and a factory that gives no detector.

#### Scenario: An added detector is used
- **WHEN** a detector is added under a new name, chosen and run
- **THEN** the lines are that detector's and the name is among the session's detectors

#### Scenario: A built-in name is refused
- **WHEN** a detector is added as `LsdCC`
- **THEN** the session reports an error and its detectors are as before

### Requirement: A color detector reads the color image
`LsdEL RCMG` SHALL detect on the loaded image's colors with the preprocessing applied, and SHALL report an error for an image without colors. Every other detector SHALL read the gray image.

#### Scenario: An edge between two colors of one gray value
- **WHEN** an image of two colors that convert to one gray value is detected by `LsdEL RCMG` and by `LsdEL`
- **THEN** `LsdEL RCMG` finds the edge and `LsdEL` finds none

#### Scenario: A gray image
- **WHEN** `LsdEL RCMG` detects on a gray image
- **THEN** an error says that it needs a color image

### Requirement: A profile sets the parameters of a detector
A session SHALL derive profile values from the prepared image, and SHALL set the parameters of the chosen detector from four values of 0 to 100 and two factors, as the profiles of `libs/algorithm` give them. For an `LsdEL` variant the values SHALL be carried over to its balanced preset and the kernel size SHALL stay. A detector without a profile SHALL be refused.

#### Scenario: A profile is applied
- **WHEN** a profile with a higher detail than the default is applied to `LsdCC`
- **THEN** its thresholds have the values the library's profile gives

#### Scenario: A variant keeps its preset in the middle
- **WHEN** the default profile is applied to `LsdEL QFSt Odd`
- **THEN** the parameters its balanced preset names have the preset's values, and its kernel size is as before

#### Scenario: A detector without a profile
- **WHEN** a profile is applied to `LsdHough`
- **THEN** an error says so and no parameter changes

#### Scenario: The image suggests a profile
- **WHEN** a profile is asked for after an image is loaded
- **THEN** the answer holds the image's four properties and the values the library's analyzer suggests
