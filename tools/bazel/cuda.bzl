"""The macro a C++ package's CUDA kernels build with.

A package's kernels live among its sources:

    libs/<package>/
        src/*.cu                    what nvcc compiles: kernels and the code calling the CUDA runtime
        src/*.cuh                   private headers of the .cu files alone
        src/*.hpp                   private headers, shared between the kernels and the library
        include/<package>/*.hpp     public headers

Only a package with kernels loads this file, as only one with bindings loads
pybind.bzl. Its library takes the kernels through if_cuda_enabled:

    project_cuda_library(name = "my_kernels")

    project_cc_library(
        name = "lib_my",
        deps = [...] + if_cuda_enabled([":my_kernels"]),
    )

Deliberate choices:

- Kernels are a target of their own beside the library, since rules_cuda's
  cuda_library is its own rule and the library's C++ files keep the strict
  warnings. A kernel target comes after the library on the link line, so it
  calls no function a .cpp file of that library defines.
- Without --//tools/bazel/features:cuda=true the target is incompatible, so
  `//...` skips it and a build needs no CUDA toolkit.
- The host code nvcc generates takes cc.bzl's BASE_WARNINGS without
  -Wpedantic, and -Werror where //tools/bazel:werror is set.
- Kernels compile as C++20, set for nvcc itself: rules_cuda drops the
  `-std=` of the C++ toolchain, and `--cxxopt` does not reach it.
"""

load("@rules_cuda//cuda:defs.bzl", "cuda_library")

# buildifier: disable=bzl-visibility
load("@rules_cuda//cuda/private:providers.bzl", "CudaToolkitInfo")
load("//tools/bazel:cc.bzl", "BASE_WARNINGS", "warning_copts")
load("//tools/bazel/features:features.bzl", "if_cuda_enabled")

CUDA_SRCS = ["src/**/*.cu"]
CUDA_PRIVATE_HDRS = ["src/**/*.cuh", "src/**/*.hpp", "src/**/*.h"]
CUDA_HDRS = ["include/**/*.hpp", "include/**/*.h"]

# The preprocessed lines nvcc hands the host compiler do not pass -Wpedantic.
CUDA_HOST_WARNINGS = [warning for warning in BASE_WARNINGS if warning != "-Wpedantic"]

def project_cuda_library(name, srcs = None, hdrs = None, **kwargs):
    """A rules_cuda cuda_library from the .cu files under src/.

    Args:
        name: the target's name.
        srcs: the kernels and private headers, instead of the globs.
        hdrs: the public headers, instead of the glob over include/.
        **kwargs: any other cuda_library argument. `copts` go to nvcc,
            `host_copts` to the host compiler, after the warnings.
    """
    if srcs == None:
        kernels = native.glob(CUDA_SRCS, allow_empty = True)
        if not kernels:
            fail("project_cuda_library in //%s found no kernels (%s)" % (
                native.package_name(),
                ", ".join(CUDA_SRCS),
            ))
        srcs = kernels + native.glob(CUDA_PRIVATE_HDRS, allow_empty = True)
    if hdrs == None:
        hdrs = native.glob(CUDA_HDRS, allow_empty = True)
    kwargs.setdefault("includes", ["include"])
    kwargs["copts"] = ["-std=c++20"] + kwargs.get("copts", [])

    # Thrust of newer toolkits refuses MSVC's traditional preprocessor.
    kwargs["host_copts"] = warning_copts(kwargs.get("host_copts", []), CUDA_HOST_WARNINGS) + select({
        Label("@platforms//os:windows"): ["/Zc:preprocessor"],
        "//conditions:default": [],
    })
    kwargs["target_compatible_with"] = kwargs.get("target_compatible_with", []) + if_cuda_enabled(
        [],
        ["@platforms//:incompatible"],
    )
    cuda_library(name = name, srcs = srcs, hdrs = hdrs, **kwargs)

_CUDA_TOOLCHAIN = "@rules_cuda//cuda:toolchain_type"

def _cuda_wheel_runtime_impl(ctx):
    local_version = ""
    requires = ctx.attr.requires
    if ctx.attr.cuda:
        toolkit = ctx.toolchains[_CUDA_TOOLCHAIN].cuda_toolkit[CudaToolkitInfo]
        local_version = "+cu%d%d" % (toolkit.version_major, toolkit.version_minor)
        release = "%d.%d" % (toolkit.version_major, toolkit.version_minor)
        requires = requires + ctx.attr.nvidia_requires.get(release, [])
    out = ctx.actions.declare_file(ctx.label.name + ".txt")
    ctx.actions.write(out, "".join([line + "\n" for line in requires]))
    return [
        DefaultInfo(files = depset([out])),
        platform_common.TemplateVariableInfo({"CUDA_LOCAL_VERSION": local_version}),
    ]

cuda_wheel_runtime = rule(
    doc = """What a wheel says of the CUDA toolkit it is built with.

Its file lists the wheel's requirements, for `requires_file`. In the wheel's
`toolchains` it gives `$(CUDA_LOCAL_VERSION)`: `+cu126` in a build with CUDA
12.6, empty without CUDA. Both come from the toolkit the build uses, so a wheel
cannot claim another. A toolkit `nvidia_requires` does not list adds no
requirement: such a wheel needs the toolkit's libraries on the machine.""",
    implementation = _cuda_wheel_runtime_impl,
    attrs = {
        "cuda": attr.bool(mandatory = True, doc = "Whether the build has CUDA: if_cuda_enabled(True, False)."),
        "nvidia_requires": attr.string_list_dict(doc = "NVIDIA's packages by toolkit release, such as 12.6."),
        "requires": attr.string_list(doc = "The requirements of every build."),
    },
    toolchains = [config_common.toolchain_type(_CUDA_TOOLCHAIN, mandatory = False)],
)
