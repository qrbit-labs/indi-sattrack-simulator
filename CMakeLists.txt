cmake_minimum_required(VERSION 3.16)
project(indi_sattrack_simulator VERSION 0.1 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

find_path(INDI_INCLUDE_DIR inditelescope.h PATH_SUFFIXES libindi REQUIRED)
find_library(INDI_DRIVER_LIBRARY indidriver REQUIRED)
find_path(NOVA_INCLUDE_DIR libnova/libnova.h REQUIRED)  # inditelescope.h uses libnova types

add_library(axis_model STATIC axis_model.cpp)
target_compile_options(axis_model PRIVATE -Wall -Wextra)

add_executable(indi_sattrack_simulator sattrack_simulator.cpp)
target_include_directories(indi_sattrack_simulator PRIVATE ${INDI_INCLUDE_DIR} ${NOVA_INCLUDE_DIR})
target_link_libraries(indi_sattrack_simulator axis_model ${INDI_DRIVER_LIBRARY})
target_compile_options(indi_sattrack_simulator PRIVATE -Wall -Wextra)

include(CTest)
if(BUILD_TESTING)
    add_executable(test_axis_model tests/test_axis_model.cpp)
    target_link_libraries(test_axis_model axis_model)
    add_test(NAME axis_model COMMAND test_axis_model)
endif()

install(TARGETS indi_sattrack_simulator RUNTIME DESTINATION bin)
install(FILES indi_sattrack_simulator.xml DESTINATION share/indi)
