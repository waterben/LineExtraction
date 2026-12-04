cmake_minimum_required(VERSION 3.5...3.27)

# Create imgproc library using automatic source detection
le_add_library(lib_imgproc
    AUTO_TESTS
    PUBLIC_DEPS
        lib_utility
        lib_geometry
        le::opencv
    PUBLIC_INCLUDES
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    TEST_DEPS
        ${CMAKE_THREAD_LIBS_INIT}
        lib_imgproc_contrib  # test_rcmg, test_susan, test_phase_cong, test_pc_variants
)

# rcmg.hpp, susan.hpp and pc_matlab.hpp wrap non-MIT code from
# third-party/contrib (RCMG: all rights reserved; SUSAN: research use only;
# MATLAB Coder phase congruency: academic license). Only comparison tools,
# evaluation and tests link this target; core libraries must not.
add_library(lib_imgproc_contrib INTERFACE)
target_link_libraries(lib_imgproc_contrib INTERFACE lib_imgproc contrib_imgproc_external contrib_matlab_coder)
