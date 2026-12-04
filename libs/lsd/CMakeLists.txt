cmake_minimum_required(VERSION 3.5...3.27)

# LSD library with automatic source detection or specific sources
le_add_library(lib_lsd
    AUTO_TESTS
    # Use automatic source detection from src/ directory
    PUBLIC_DEPS
        lib_imgproc
        lib_edge
        lib_geometry
        lib_utility
        le::opencv
    PUBLIC_INCLUDES
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    TEST_DEPS
        ${CMAKE_THREAD_LIBS_INIT}
        lib_lsd_contrib  # test_lsd_edge_cases and test_lsd_implementations
)

# LsdFGioi (lsd_fgioi.hpp) and LsdEDLZ (lsd_edlz.hpp) wrap non-MIT code from
# third-party/contrib/lsd_external (AGPL-3.0 LSD, EDLines). Only comparison
# tools, evaluation and tests link this target; core libraries must not.
add_library(lib_lsd_contrib INTERFACE)
target_link_libraries(lib_lsd_contrib INTERFACE lib_lsd contrib_lsd_external)
