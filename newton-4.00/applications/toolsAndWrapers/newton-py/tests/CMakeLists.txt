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

#set (projectName "tests")
#project(${projectName})
#
#message (${projectName})
#
##source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}/" FILES ${CPP_SOURCE})
#
##add_definitions(-D_CRT_SECURE_NO_WARNINGS)
##include_directories(.)
##include_directories(install/source)
##include_directories(pybind11/include)
#
##message ("$ENV{Python}/Include")
##link_directories("$ENV{Python}/Libs")
##include_directories("$ENV{Python}/Include")
#
##add_library(${projectName} SHARED ${CPP_SOURCE})
#
#file(GLOB PY_SOURCE *.py)
#
##set (pySrc "${CMAKE_CURRENT_SOURCE_DIR}")
##list(APPEND PY_SOURCE *.py)
#
##if (MSVC OR MINGW)
##  set (pySuffix ".pyd")
##else()
##  set (pySuffix ".so")
##endif()
#
##foreach(file IN LISTS PY_SOURCE)
##	message ("copy ${pySrc}/${file} to ${wrapper}/${projectName}/${file}")
##	add_custom_command(
##	TARGET ${projectName} POST_BUILD COMMAND ${CMAKE_COMMAND}
##	ARGS -E copy ${pySrc}/${file} ${wrapper}/${projectName}/${file})
##endforeach()
#
#add_custom_target(${projectName} SOURCES ${PY_SOURCE})

set(projectName "tests")
project(${projectName} LANGUAGES CXX)

message (${projectName})

# 1. Locate Python 3
find_package(Python3 COMPONENTS Interpreter REQUIRED)

# 2. Explicitly grab .py files from the source directory
file(GLOB PY_SOURCE CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/*.py")

# Set the main entry script you want to run/debug
set(ENTRY_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/main.py")

# 3. Create the utility target (runs the script when you Build the target)
add_custom_target(${projectName}
    COMMAND ${Python3_EXECUTABLE} "${ENTRY_SCRIPT}"
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    SOURCES ${PY_SOURCE}
    COMMENT "Running ${ENTRY_SCRIPT}..."
)

# 4. Configure Visual Studio F5 (Start Debugging / Start Without Debugging)
set_target_properties(${projectName} PROPERTIES
    VS_DEBUGGER_COMMAND "${Python3_EXECUTABLE}"
    VS_DEBUGGER_COMMAND_ARGUMENTS "\"${ENTRY_SCRIPT}\""
    VS_DEBUGGER_WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
)
