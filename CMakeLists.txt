set(TOP_PNC_CMAKE_SOURCE_DIR ${CMAKE_CURRENT_LIST_DIR} CACHE INTERNAL "TOP PATH DIR")
set(TOP_PNC_CMAKE_BINARY_DIR ${CMAKE_CURRENT_BINARY_DIR} CACHE INTERNAL "TOP binanry DIR")
include(${TOP_PNC_CMAKE_SOURCE_DIR}/config/cmake/Config.cmake)
add_subdirectory(common)
add_subdirectory(configs)
add_subdirectory(control)
add_subdirectory(planning)
#add_subdirectory(mapmatch_package)
#add_subdirectory(simulator)
file(GLOB DAG_FILES
        ${CMAKE_CURRENT_SOURCE_DIR}/dag/*.dag
    )
install(FILES ${DAG_FILES} DESTINATION dag/)

install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/configs
    DESTINATION conf/pnc)