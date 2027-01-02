# gpu-device-input Specification

## Purpose
Defines how the switched stages of `libs/gpu` take an image that lies on the CUDA
device already, and how a caller gives their work a CUDA stream: which stages take
it, what they give, how the caller orders its own writes, and what is refused.

## Requirements

### Requirement: The stages take an image that is on the device

`LsdChains`, `LineStream`, `SwitchedGradient`, `SwitchedQuadratureLgf` and
`SwitchedPhaseCongruency` SHALL take a `DeviceImageView` of a gray 8-bit image in
the memory of the policy's device, and give the results they give for the same
pixels in host memory on the same backend. Where the device runs the work they MUST
NOT upload the image. In mode `auto` the device SHALL be taken for a view whatever
its size. A view of a region of a larger device image SHALL be treated as an image
of its own. Where the policy takes the CPU, or the device fails, the image SHALL be
copied to the host and processed there. The public header of the view MUST name no
CUDA type.

#### Scenario: The same pixels on the device and in host memory

- **WHEN** a stage processes a view of an image and then the image itself, both on
  the device
- **THEN** the two results are equal

#### Scenario: The policy takes the CPU

- **WHEN** a stage with the mode `cpu` processes a view
- **THEN** it gives the CPU's result of the same pixels

### Requirement: A view that does not fit is refused

A stage SHALL refuse with `std::invalid_argument` a view that is empty, is not
`CV_8UC1`, has a row step shorter than a row, names another device than the
policy's, or whose memory is not on that device. A build without CUDA SHALL refuse
every view.

#### Scenario: A view of host memory

- **WHEN** a view holds the address of a host image
- **THEN** the call throws `std::invalid_argument`

### Requirement: The caller chooses the stream

Each of the calls that take an image SHALL accept a `DeviceStream` and run its
device work on it, after what was queued there before. Without one they SHALL use
the default stream, and existing calls MUST behave as before. Work on a
non-blocking stream of its own MUST NOT wait for work on another stream.
`LineStream` SHALL detect on a non-blocking stream of its own.

#### Scenario: Another stream is held

- **WHEN** another non-default stream is held and a detection runs on its own
  non-blocking stream
- **THEN** the detection returns its segments without waiting for the held stream

#### Scenario: One object on two streams

- **WHEN** a gradient or filter object is given a second image on another stream
  while its work for the first is still queued
- **THEN** its results are those of the second image

### Requirement: A pushed device frame may be written again on the same stream

`LineStream::push` of a view SHALL queue the copy of the frame on the caller's
stream before it returns, so that work the caller queues on that stream afterwards
does not change the frame that is detected.

#### Scenario: The caller overwrites its image on the same stream

- **WHEN** the caller pushes a view with its stream and then queues an overwrite of
  the image on that stream
- **THEN** the result holds the segments of the frame as it was pushed
