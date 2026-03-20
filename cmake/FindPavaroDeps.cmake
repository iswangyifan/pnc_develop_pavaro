# FindPavaroDeps.cmake
# Unified dependency finder for Pavaro pnc module
# Supports: Boost, Eigen3, yaml-cpp, osqp, absl, glog, gflags

function(find_pavaro_dependency dep_name)

    cmake_parse_arguments(ARG "REQUIRED" "" "" ${ARGN})

    # Try standard find_package first (without REQUIRED so we can fallback)
    # Pass unparsed arguments (like COMPONENTS)
    find_package(${dep_name} ${ARG_UNPARSED_ARGUMENTS} QUIET)

    # If not found, try to find in sysroot/thirdparty if we are cross-compiling or in standalone mode
    if(NOT ${dep_name}_FOUND)
        if(DEFINED ENV{PROJECT_LOCAL_THRLIB} AND DEFINED ENV{TARGET_DESTDIR})
             set(THIRDPARTY_DIR "$ENV{PROJECT_LOCAL_THRLIB}/$ENV{TARGET_DESTDIR}")

             if(dep_name STREQUAL "yaml-cpp")
                 set(yaml-cpp_DIR "${THIRDPARTY_DIR}/yaml-cpp/lib/cmake/yaml-cpp")
                 find_package(yaml-cpp QUIET NO_DEFAULT_PATH PATHS "${THIRDPARTY_DIR}/yaml-cpp")
             elseif(dep_name STREQUAL "osqp")
                 # osqp for MPC controller
                 set(osqp_DIR "${THIRDPARTY_DIR}/osqp/lib/cmake/osqp")
                 find_package(osqp QUIET NO_DEFAULT_PATH PATHS "${THIRDPARTY_DIR}/osqp")
                 if(NOT osqp_FOUND)
                     # Try manual search for osqp
                     set(osqp_INCLUDE_DIRS "${THIRDPARTY_DIR}/osqp/include")
                     file(GLOB osqp_LIB "${THIRDPARTY_DIR}/osqp/lib/libosqp.so")
                     if(osqp_LIB AND EXISTS "${osqp_INCLUDE_DIRS}/osqp/osqp.h")
                         set(osqp_LIBRARIES ${osqp_LIB})
                         set(osqp_FOUND TRUE)
                         message(STATUS "Found osqp (manual): ${osqp_LIB}")
                     endif()
                 endif()
             elseif(dep_name STREQUAL "absl")
                 # Abseil C++ library
                 set(absl_DIR "${THIRDPARTY_DIR}/absl/lib/cmake/absl")
                 find_package(absl QUIET NO_DEFAULT_PATH PATHS "${THIRDPARTY_DIR}/absl")
                 if(NOT absl_FOUND)
                     # Try manual search for absl
                     set(absl_INCLUDE_DIRS "${THIRDPARTY_DIR}/absl/include")
                     file(GLOB absl_LIBS "${THIRDPARTY_DIR}/absl/lib/libabsl_*.so")
                     if(absl_LIBS AND EXISTS "${absl_INCLUDE_DIRS}/absl/strings/str_cat.h")
                         set(absl_LIBRARIES ${absl_LIBS})
                         set(absl_FOUND TRUE)
                         message(STATUS "Found absl (manual): ${absl_LIBS}")
                     endif()
                 endif()
             elseif(dep_name STREQUAL "Eigen3")
                 set(Eigen3_DIR "${THIRDPARTY_DIR}/eigen3/share/eigen3/cmake")
                 find_package(Eigen3 QUIET NO_DEFAULT_PATH PATHS "${THIRDPARTY_DIR}/eigen3")
             elseif(dep_name STREQUAL "Boost")
                 # Fallback for Boost in sysroot
                 if(NOT DEFINED CMAKE_SYSROOT OR CMAKE_SYSROOT STREQUAL "")
                     if("$ENV{TARGET_DESTDIR}" MATCHES "j6m")
                         set(CMAKE_SYSROOT "/opt/aarch64-cross-system/aarch64-buildroot-linux-gnu/sysroot")
                     endif()
                 endif()

                 message(STATUS "Checking for Boost in sysroot: ${CMAKE_SYSROOT}")
                 if(DEFINED CMAKE_SYSROOT)
                     set(Boost_INCLUDE_DIRS "${CMAKE_SYSROOT}/usr/include")
                     file(GLOB Boost_SYSTEM_LIB "${CMAKE_SYSROOT}/usr/lib/*/libboost_system.so")
                     message(STATUS "Boost_SYSTEM_LIB glob result: ${Boost_SYSTEM_LIB}")
                     if(Boost_SYSTEM_LIB)
                        set(Boost_LIBRARIES ${Boost_SYSTEM_LIB})
                        set(Boost_FOUND TRUE)
                     else()
                        # Try without arch dir
                        file(GLOB Boost_SYSTEM_LIB_FLAT "${CMAKE_SYSROOT}/usr/lib/libboost_system.so")
                        if(Boost_SYSTEM_LIB_FLAT)
                            set(Boost_LIBRARIES ${Boost_SYSTEM_LIB_FLAT})
                            set(Boost_FOUND TRUE)
                        endif()
                     endif()
                 endif()
             endif()
        endif()
    endif()

    # Export variables to parent scope if found
    if(${${dep_name}_FOUND})
        if(DEFINED ${dep_name}_INCLUDE_DIRS)
            set(${dep_name}_INCLUDE_DIRS ${${dep_name}_INCLUDE_DIRS} PARENT_SCOPE)
        endif()
        if(DEFINED ${dep_name}_LIBRARIES)
            set(${dep_name}_LIBRARIES ${${dep_name}_LIBRARIES} PARENT_SCOPE)
        endif()
    else()
        if(ARG_REQUIRED)
            message(FATAL_ERROR "Could NOT find ${dep_name} (required)")
        endif()
    endif()
endfunction()
