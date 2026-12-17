"""Feature flags for conditional compilation in LineExtraction project.

This provides feature detection and conditional compilation.
Features can be enabled/disabled via command line flags.

Example usage:
  bazel build --//tools/bazel/features:qt5=true //...
  bazel build --//tools/bazel/features:cuda=false //...
"""

# Feature configuration helpers
def if_qt5_enabled(if_true, if_false = []):
    """Conditionally include dependencies if Qt5 is enabled."""
    return select({
        "//tools/bazel/features:qt5_enabled": if_true,
        "//conditions:default": if_false,
    })

def if_cuda_enabled(if_true, if_false = []):
    """Conditionally include dependencies if CUDA is enabled."""
    return select({
        "//tools/bazel/features:cuda_enabled": if_true,
        "//conditions:default": if_false,
    })

def if_cppoptlib_enabled(if_true, if_false = []):
    """Conditionally include dependencies if the cppoptlib line optimizer is enabled."""
    return select({
        "//tools/bazel/features:cppoptlib_enabled": if_true,
        "//conditions:default": if_false,
    })

def if_opengl_enabled(if_true, if_false = []):
    """Conditionally include dependencies if OpenGL is enabled."""
    return select({
        "//tools/bazel/features:opengl_enabled": if_true,
        "//conditions:default": if_false,
    })
