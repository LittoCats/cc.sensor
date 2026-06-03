######################################################################
# @author      : 程巍巍 (littocats@gmail.com)
# @file        : CMakeLists
# @created     : Friday May 22, 2026 10:42:26    
#
# @uuid        : c09660068cbf9041c9369fa1947d40bc
######################################################################

cmake_minimum_required(VERSION 3.25)
project(sensor_context)

if (MSVC)
    add_compile_options("$<$<C_COMPILER_ID:MSVC>:/utf-8>")
    add_compile_options("$<$<CXX_COMPILER_ID:MSVC>:/utf-8>")
endif ()

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include_directories(${CMAKE_CURRENT_LIST_DIR}/include)
add_library(sensor_context INTERFACE include/sensor/context.h)
add_library(sensor::context ALIAS sensor_context)
set_target_properties(sensor_context PROPERTIES EXPORT_NAME "context")

target_include_directories(sensor_context
    INTERFACE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

install(TARGETS sensor_context
    EXPORT sensor-targets
)

install(EXPORT sensor-targets
    NAMESPACE sensor::
    DESTINATION lib/cmake/sensor
)

install(FILES include/sensor/context.h
    DESTINATION include/sensor
)

export(EXPORT sensor-targets
    NAMESPACE sensor::
    FILE sensorTargets.cmake
)

if (EXISTS "${CMAKE_CURRENT_LIST_DIR}/__test__")
    add_executable(test
        "__test__/__main__.cc"
        "__test__/buffer.test.cc"
        "__test__/context.test.cc"
    )
    target_link_libraries(test PRIVATE sensor::context)
endif ()