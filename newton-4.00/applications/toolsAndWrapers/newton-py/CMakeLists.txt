# Copyright (c) <2014-2017> <Newton Game Dynamics>
#
# This software is provided 'as-is', without any express or implied
# warranty. In no event will the authors be held liable for any damages
# arising from the use of this software.
#
# Permission is granted to anyone to use this software for any purpose,
# including commercial applications, and to alter it and redistribute it
# freely.

cmake_minimum_required(VERSION 3.10.0 FATAL_ERROR)

option("NEWTON_SINGLE_PRECISION" "generate single precision" OFF)

set (projectName "newtonPy")
project(${projectName})
set (CMAKE_CXX_STANDARD 17)

message (${projectName})

if(NOT NEWTON_SINGLE_PRECISION)
	add_definitions(-DD_NEWTON_USE_DOUBLE)
endif()

# source and header files
file(GLOB CPP_SOURCE 
	*.h
	*.cpp
	install/source/*.h
	install/source/*.c
	install/source/*.cpp
)

source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}/" FILES ${CPP_SOURCE})

add_definitions(-D_CRT_SECURE_NO_WARNINGS)

include_directories(.)
include_directories(install/source)
include_directories(pybind11/include)

link_directories("$ENV{Python}/Libs")
include_directories("$ENV{Python}/Include")

add_library(${projectName} SHARED ${CPP_SOURCE})

if (MSVC OR MINGW)
  set (pySuffix ".pyd")
else()
  set (pySuffix ".so")
endif()
set_target_properties(${projectName} PROPERTIES PREFIX "" SUFFIX ${pySuffix})

add_subdirectory(tests)

message ("${CMAKE_CURRENT_SOURCE_DIR}/tests/$<TARGET_FILE_NAME:${projectName}>")
add_custom_command(
    TARGET ${projectName} POST_BUILD COMMAND ${CMAKE_COMMAND} -E copy_if_different
    "$<TARGET_FILE:${projectName}>" "${CMAKE_CURRENT_SOURCE_DIR}/tests/${projectName}${pySuffix}")