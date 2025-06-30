cmake_minimum_required(VERSION 3.16)
project(ixcom_sdk
        VERSION 1.0
        LANGUAGES CXX)
set(CMAKE_VERBOSE_MAKEFILE OFF)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED YES)
if(${CMAKE_VERSION} VERSION_GREATER_EQUAL "3.27.0")
    cmake_policy(SET CMP0144 NEW)
endif ()

########################################################################################################################
# Compiler options
########################################################################################################################
add_definitions(-Wno-deprecated)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Werror" )

########################################################################################################################
# iXCOM lib source list.
########################################################################################################################
# Dependencies of this project.
set(ixcom_srcs
        ${PROJECT_SOURCE_DIR}/src/ixcom.cpp
        ${PROJECT_SOURCE_DIR}/src/crc16.cpp
        ${PROJECT_SOURCE_DIR}/src/xcom_parser.cpp
        ${PROJECT_SOURCE_DIR}/src/tcp_client.cpp
)
include_directories(
        ${PROJECT_SOURCE_DIR}/include/
)

################################################################################
# example
################################################################################
if(NOT WIN32)
    set(EXAMPLE_DIR ./example)
    add_subdirectory(${EXAMPLE_DIR})
endif()


