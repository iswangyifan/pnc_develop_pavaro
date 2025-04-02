cmake_minimum_required(VERSION 3.8)

project(pnc_configs_package)

# install to default directory using colcon
#file(GLOB CONFIG_FILES
#    ${CMAKE_CURRENT_SOURCE_DIR}/*
#)
#install(FILES ${CONFIG_FILES} DESTINATION conf/pnc/)
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/ DESTINATION conf/pnc/
        FILES_MATCHING PATTERN "*.txt"  PATTERN "*.conf"
        PATTERN "CMakeLists.txt" EXCLUDE)

