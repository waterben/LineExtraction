## MODIFIED Requirements

### Requirement: The line chain detector is a line segment detector with the settings of `LsdCC`

`LsdChains<FT>` SHALL derive from `LsdBase<FT>` and give the segments through its
interface. Its settings SHALL be the named values `nms_th_low`, `nms_th_high`,
`edge_min_pixels`, `edge_max_gap`, `split_error_distance`, `line_flags` and
`grad_kernel_size`, with `LsdCC`'s defaults 0.004, 0.012, 10, 0, 2, 0 and 3. A threshold
outside (0, 1], fewer than 2 pixels, a gap outside 0 to 32767, an error distance that
is not a positive finite number, a flag other than `CC_CORNER_RULE` and a kernel of
other than 3 or 5 taps MUST be refused with `std::invalid_argument` and leave the
setting as it was. `detect` MUST refuse with `std::invalid_argument` an upper
threshold below the lower one, an image that is empty or not `CV_8UC1`, and one
with more than 32767 rows or columns; no lines of an earlier image remain then.

#### Scenario: Used through the base class

- **WHEN** a program detects through `LsdBase<float>` and reads the segments, the
  lines and the endpoints
- **THEN** all three have one entry per segment, of the last image only

#### Scenario: A setting changes the result

- **WHEN** a named value is set and an image is detected again
- **THEN** the segments are those of the new setting

#### Scenario: Bad input is refused

- **WHEN** a setting is out of range, or the image is a color image
- **THEN** `std::invalid_argument` is thrown

#### Scenario: A flag of `LsdCC` the detector does not know

- **WHEN** `line_flags` is set to a value with another flag than `CC_CORNER_RULE`
- **THEN** `std::invalid_argument` is thrown and the flags stay as they were

### Requirement: The device finds the segments of the CPU

On a CUDA device `detect` SHALL return as many segments as on the CPU, in the
same order, each with the same normal, distance and ends up to a tolerance for the
rounding of the fit, in a build whose CPU code does not fuse a multiplication and
an addition. This SHALL hold with a gap search and with the corner rule too.

#### Scenario: Device and CPU agree

- **WHEN** images of several sizes are detected on a device and on the CPU, one
  after the other with one detector, with several settings, some of them with a gap
  search and the corner rule
- **THEN** the segments agree

#### Scenario: No device

- **WHEN** a device test runs on a machine without a CUDA device
- **THEN** it is skipped, or fails where `LSFM_REQUIRE_CUDA_DEVICE` is set

## ADDED Requirements

### Requirement: Chains are joined over gaps

With an `edge_max_gap` above 0, a pixel that no neighbor can follow SHALL step on in
its direction, for at most that many pixels, and claim the first pixel it finds ahead
that has the same direction and begins a chain: straight ahead or, failing that, one
turn to either side. The search MUST end at an edge pixel in its way and at the border
of the image. Of several claims on one pixel the one with the shortest gap SHALL be
kept, then one that goes straight on, then that of the first claimant in row-major
order. Joined chains SHALL count as one for the fewest pixels and the upper threshold.

#### Scenario: A gap as wide as allowed

- **WHEN** two pixels are missing in a straight edge
- **THEN** both parts are one chain with a largest gap of 2, and two chains with one of 1

#### Scenario: Something lies in the gap

- **WHEN** an edge pixel of another edge lies between the two parts
- **THEN** they stay two chains

#### Scenario: Two chains end before the same one

- **WHEN** the last pixels of two chains claim the same pixel
- **THEN** one of the two is joined, by the order of the rules and not by the order of
  the computation

### Requirement: The corner rule cuts chains where they turn sharply

With `CC_CORNER_RULE` in `line_flags`, a chain SHALL be cut where its direction changes
by more than one turn of 45 degrees within the next steps, so that no segment holds
points from both sides of the cut. A staircase and a bend of one turn MUST NOT be cut.

#### Scenario: A right angle

- **WHEN** a chain runs along two sides that meet at a right angle
- **THEN** it is cut once, and each segment has the points of one side

#### Scenario: A straight edge with steps

- **WHEN** a chain runs along an edge with a small slope
- **THEN** it is not cut
