cmake_minimum_required(VERSION 3.20)
project(xovium_sim VERSION 0.1.0 LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Python3 3.9 REQUIRED COMPONENTS Interpreter)
set(AIRFRAME "${CMAKE_CURRENT_SOURCE_DIR}/models/cessna.xovmodel")
set(GENERATED "${CMAKE_CURRENT_BINARY_DIR}/generated")
add_custom_command(OUTPUT "${GENERATED}/cessna.hpp"
    COMMAND Python3::Interpreter "${CMAKE_CURRENT_SOURCE_DIR}/tools/model.py"
        "${AIRFRAME}" --header "${GENERATED}/cessna.hpp"
    DEPENDS tools/model.py "${AIRFRAME}" VERBATIM)
add_library(xovium_core src/physics.cpp "${GENERATED}/cessna.hpp")
target_link_libraries(xovium_core PUBLIC Eigen3::Eigen)
target_include_directories(xovium_core PUBLIC include PRIVATE "${GENERATED}")

add_executable(xovium-sim src/main.cpp)
target_link_libraries(xovium-sim PRIVATE xovium_core)
set(PX4_BUILD "${CMAKE_CURRENT_SOURCE_DIR}/../xovium/px4/source/build/px4_sitl_default" CACHE PATH "PX4 SITL build")
option(XOVIUM_PX4 "Build the SITL bridge when MAVLink headers are available" ON)
if(XOVIUM_PX4)
    find_path(MAVLINK_INCLUDE_DIR common/mavlink.h
        HINTS "${PX4_BUILD}/mavlink" "$ENV{PX4_BUILD}/mavlink"
              "$ENV{HOME}/PX4-Autopilot/build/px4_sitl_default/mavlink")
    if(MAVLINK_INCLUDE_DIR)
        message(STATUS "PX4 enabled using ${MAVLINK_INCLUDE_DIR}")
        target_sources(xovium-sim PRIVATE src/px4.cpp)
        target_include_directories(xovium-sim SYSTEM PRIVATE "${MAVLINK_INCLUDE_DIR}")
        target_compile_definitions(xovium-sim PRIVATE XOVIUM_PX4)
    else()
        message(WARNING "MAVLink missing. Building demo only. Set -DMAVLINK_INCLUDE_DIR=<PX4 build>/mavlink")
    endif()
endif()
foreach(target xovium_core xovium-sim)
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
endforeach()

include(CTest)
if(BUILD_TESTING)
    add_executable(core_tests tests/core.cpp)
    target_link_libraries(core_tests PRIVATE xovium_core)
    add_test(NAME physics COMMAND core_tests)
    add_test(NAME integration COMMAND Python3::Interpreter
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/integration.py" $<TARGET_FILE:xovium-sim>)
endif()
