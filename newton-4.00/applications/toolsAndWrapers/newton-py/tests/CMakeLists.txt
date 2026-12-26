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

##set (wrapper "${PROJECT_BINARY_DIR}")
##foreach(file IN LISTS PY_SOURCE)
##	message ("copy ${pySrc}/${file} to ${wrapper}/${projectName}/${file}")
##	add_custom_command(
##	TARGET ${projectName} POST_BUILD COMMAND ${CMAKE_COMMAND}
##	ARGS -E copy ${pySrc}/${file} ${wrapper}/${projectName}/${file})
##endforeach()

set(projectName "tests")
project(${projectName} LANGUAGES CXX)

message (${projectName})

# 1. Locate Python 3
find_package(Python3 COMPONENTS Interpreter REQUIRED)

# Use the same Python path as your root CMakeLists.txt
set(PYTHON_EXE "$ENV{Python}\\python.exe")

# Convert backslashes so CMake/VS doesn't trip over escape characters
message (${PYTHON_EXE})
file(TO_CMAKE_PATH "${PYTHON_EXE}" PYTHON_EXE)

# 2. Explicitly grab .py files from the source directory
file(GLOB PY_SOURCE CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/*.py")

# Set the main entry script you want to run/debug
set(ENTRY_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/main.py")

file(TO_NATIVE_PATH "${Python3_EXECUTABLE}" NATIVE_PYTHON_EXE)
file(TO_NATIVE_PATH "${CMAKE_CURRENT_SOURCE_DIR}" NATIVE_WORK_DIR)
file(TO_NATIVE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/main.py" NATIVE_ENTRY_SCRIPT)

# 3. Create the utility target (runs the script when you Build the target)
add_custom_target(${projectName}
    COMMAND ${Python3_EXECUTABLE} "${ENTRY_SCRIPT}"
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    SOURCES ${PY_SOURCE}
    COMMENT "Running ${ENTRY_SCRIPT}..."
)

# 4. Configure Visual Studio F5 (Start Debugging / Start Without Debugging)
set_target_properties(${projectName} PROPERTIES
    VS_DEBUGGER_COMMAND "${NATIVE_PYTHON_EXE}"
    VS_DEBUGGER_COMMAND_ARGUMENTS "\"${NATIVE_ENTRY_SCRIPT}\""
    VS_DEBUGGER_WORKING_DIRECTORY "${NATIVE_WORK_DIR}")