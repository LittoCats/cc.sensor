######################################################################
# @author      : 程巍巍 (littocats@gmail.com)
# @file        : CMakeLists
# @created     : Friday May 22, 2026 10:42:26    
#
# @uuid        : c09660068cbf9041c9369fa1947d40bc
######################################################################

cmake_minimum_required(VERSION 3.25)
project(sensor_context)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if (MSVC)
    add_compile_options("$<$<C_COMPILER_ID:MSVC>:/utf-8>")
    add_compile_options("$<$<CXX_COMPILER_ID:MSVC>:/utf-8>")
endif ()

add_library(sensor_context INTERFACE include/sensor/context.h)

# Test executable
add_executable(test
        "__test__/__main__.cc"
        "__test__/buffer.test.cc"
        "__test__/context.test.cc"
)
target_include_directories(test PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries(test PRIVATE sensor_context)
