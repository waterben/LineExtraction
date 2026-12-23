## MODIFIED Requirements

### Requirement: The switched gradient follows the backend policy

`SwitchedGradient::process` SHALL ask `choose_backend` with the operation name
`gradient.<kind>.<kernel size>`, the pixel count of the image and an input that
is not on the GPU, and SHALL run the CPU gradient when it returns the CPU and the
GPU gradient when it returns CUDA. It MUST report the backend it ran last and
the reason of the choice.

#### Scenario: The CPU mode runs the CPU gradient

- **WHEN** the policy's mode is `cpu` and an image is processed
- **THEN** the gradient runs on the CPU and reports the CPU as its backend

#### Scenario: A build without CUDA runs on the CPU in every mode

- **WHEN** the build has no CUDA and the mode is `cuda` or `auto`
- **THEN** the gradient runs on the CPU and gives the same result as the CPU
  gradient of `lib_imgproc`

#### Scenario: A kernel the GPU cannot run stays on the CPU

- **WHEN** the gradient is a Gaussian derivative whose kernel has more than 31
  taps and the mode is `cuda`
- **THEN** the gradient runs on the CPU and the reason names the kernel size

#### Scenario: A Sobel the backends could round differently stays on the CPU

- **WHEN** the gradient is a Sobel of 9 taps or more, whose scaled weights have fractions,
  and the mode is `cuda`
- **THEN** the gradient runs on the CPU and the reason names the rounding

#### Scenario: A response that is not exact in float stays on the CPU

- **WHEN** the gradient is a Gaussian derivative whose response to an 8-bit image can
  exceed 2^24 and the mode is `cuda`
- **THEN** the gradient runs on the CPU and the reason names the response

#### Scenario: An image the kernel reaches across stays on the CPU

- **WHEN** an image side is no larger than half the kernel's taps and the mode is
  `cuda`
- **THEN** the gradient runs on the CPU, because the GPU's border handling
  differs from the CPU's there

#### Scenario: A region of a larger image stays on the CPU

- **WHEN** the image is a region of a larger one and the mode is `cuda`
- **THEN** the gradient runs on the CPU, which reads the pixels around the
  region from its parent

#### Scenario: A device error falls back to the CPU

- **WHEN** the device fails while processing an image
- **THEN** the image runs on the CPU, the reason names the failure and no
  half-written result is returned
