# PNC sub-packages
# Note: Simulator is skipped on J6M platform (RViz not available on ARM)
set(PNC_SOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR})
set(PNC_BINARY_DIR ${CMAKE_CURRENT_BINARY_DIR})
set(GUARD_DIR $ENV{PROJECT_LOCAL_THRLIB}/$ENV{TARGET_DESTDIR}/guard)
add_subdirectory(common)
add_subdirectory(control)
add_subdirectory(planning)
#add_subdirectory(simulator)
