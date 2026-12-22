"""The macros a C++ package's Python bindings build with.

A package's bindings live beside it, in a Bazel package of their own:

    libs/<package>/python/
        BUILD.bazel
        src/*_binding.cpp, *.hpp     reusable binding code, a pybind_library
        src/module_<name>.cpp        the extension module, PYBIND11_MODULE
        tests/test_<name>.py         one py_test per file

`project_pybind_module` builds the extension, writes its `.pyi` type stub
inside the build with pybind11-stubgen, so the stub cannot drift from the
C++, and wraps both in a `<name>_py` py_library. `project_pybind_tests` imports
it from Python, and //python:lsfm_wheel packages every module with its stub.

Deliberate choices:

- The extension's name is its Python import name, `le_<package>`; the
  Python package `lsfm` re-exports them.
- An extension that imports another at load time names that one's `.so` in
  `stub_deps`, so stubgen can resolve its types.
- Everything that loads the extension into Python -- the stub, the
  py_library and the tests -- is tagged `no-sanitizers`. An instrumented
  extension cannot load into an interpreter that is not, so the `asan`,
  `ubsan` and `tsan` configurations in .bazelrc skip the tag; the extension
  itself still builds under them.
- Binding code compiles with cc.bzl's BASE_WARNINGS, relaxed where pybind11's
  own macros trip them (PYBIND_RELAXED).
- `tags = ["contrib"]` marks bindings of non-MIT code, which
  `--build_tag_filters=-contrib` and the wheel leave out.
"""

load("@pybind11_bazel//:build_defs.bzl", "pybind_extension", "pybind_library")
load("@rules_python//python:defs.bzl", "py_library", "py_test")
load("//tools/bazel:cc.bzl", "BASE_WARNINGS", "warning_copts")

# The CPython the extensions are built against, as a wheel tag.
PYTHON_TAG = "cp312"

TESTS = ["tests/**/test_*.py"]

# Where NVIDIA's PyPI packages put the libraries a CUDA build links, seen from
# an extension at the top of site-packages. The loader searches here before the
# system's paths, so an installed wheel needs no toolkit on the machine.
CUDA_RPATHS = [
    "-Wl,-rpath,$$ORIGIN/nvidia/%s/lib" % package
    for package in ["cuda_runtime", "cublas", "cufft", "npp"]
]

# pybind11 macros generate code that trips these.
PYBIND_RELAXED = [
    "-Wno-effc++",
    "-Wno-old-style-cast",
    "-Wno-conversion",
    "-Wno-sign-conversion",
    "-Wno-zero-as-null-pointer-constant",
    "-Wno-unused-parameter",
]

def pybind_copts(copts = []):
    """BASE_WARNINGS relaxed for pybind11, -Werror where set, then a target's own copts.

    Args:
        copts: the target's own copts.

    Returns:
        The copts list to compile binding code with.
    """
    return warning_copts(PYBIND_RELAXED + copts, BASE_WARNINGS)

def project_pybind_library(name, **kwargs):
    """A pybind_library of binding code other modules can link.

    Args:
        name: the target's name.
        **kwargs: any other pybind_library argument.
    """
    kwargs["copts"] = pybind_copts(kwargs.get("copts", []))
    pybind_library(name = name, **kwargs)

def project_pybind_module(name, deps, srcs = None, py_deps = [], stub_deps = [], tags = [], visibility = None, **kwargs):
    """A pybind11 extension, its generated stub, and a py_library of both.

    Defines `:<name>` (the extension), `:<name>_pyi` (its stub) and
    `:<name>_py`, the py_library a test or a wheel depends on.

    Args:
        name: the extension's name, which is its Python import name.
        deps: the C++ libraries it binds.
        srcs: its sources, instead of src/module_<name>.cpp.
        py_deps: the `_py` libraries of the extensions it imports.
        stub_deps: the `.so` labels of those extensions, for stubgen.
        tags: tags for every target, such as `contrib`.
        visibility: visibility of every target; public by default.
        **kwargs: any other pybind_extension argument; copts come after
            the warnings pybind_copts adds, linkopts before CUDA_RPATHS.
    """
    files = srcs if srcs != None else ["src/module_%s.cpp" % name]
    visibility = visibility or ["//visibility:public"]
    copts = pybind_copts(kwargs.pop("copts", []))
    linkopts = kwargs.pop("linkopts", []) + select({
        "//tools/bazel/features:cuda_enabled_on_linux": CUDA_RPATHS,
        "//conditions:default": [],
    })
    pybind_extension(name = name, srcs = files, deps = deps, copts = copts, linkopts = linkopts, tags = tags, visibility = visibility, **kwargs)

    extension = ":%s.so" % name
    dirs = " ".join(["$$(dirname $(location %s))" % so for so in [extension] + stub_deps])
    native.genrule(
        name = name + "_pyi",
        srcs = [extension] + stub_deps,
        outs = [name + ".pyi"],
        cmd = "$(location //tools/bazel/python:run_stubgen) %s $(@D) %s" % (name, dirs),
        tools = ["//tools/bazel/python:run_stubgen"],
        tags = tags + ["no-sanitizers"],
        visibility = visibility,
    )

    # The project_pybind_module tag is how tools/bazel/python/bridge.py finds
    # every extension and copies it into the uv environment.
    py_library(
        name = name + "_py",
        data = [":" + name, ":%s_pyi" % name],
        deps = py_deps,
        imports = ["."],
        tags = tags + ["no-sanitizers", "project_pybind_module"],
        visibility = visibility,
    )

def project_pybind_tests(deps, srcs = None, **kwargs):
    """One py_test per tests/**/test_*.py, named after its file.

    Each file ends in a `__main__` block that runs pytest on itself and exits
    with its status, which `make py-test-exit-check` holds it to.

    Args:
        deps: dependencies of every test, typically the module's `_py` library.
        srcs: the test files, instead of the glob.
        **kwargs: any other py_test argument, given to every test.
    """
    files = srcs if srcs != None else native.glob(TESTS, allow_empty = True)
    if not files:
        fail("project_pybind_tests in //%s found no tests (%s)" % (native.package_name(), ", ".join(TESTS)))
    tags = kwargs.pop("tags", [])
    for src in files:
        py_test(
            name = src.split("/")[-1].removesuffix(".py"),
            srcs = [src],
            main = src,
            deps = deps,
            tags = tags + ["no-sanitizers"],
            **kwargs
        )
