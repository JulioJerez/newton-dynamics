cmake_minimum_required(VERSION 3.10.0 FATAL_ERROR)

project("usdToMesh")
set (projectName "usdToMesh")

set(CMAKE_CXX_STANDARD 17)

file(GLOB CPP_SOURCE 
	*.h 
	*.cpp
	install/source/*.h
	install/source/*.c
	install/source/*.cpp)

source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}/" FILES ${CPP_SOURCE})

add_definitions(-D_CRT_SECURE_NO_WARNINGS)

include_directories (lightUsdSdk/include)
include_directories (lightUsdSdk/include/prim)
include_directories (lightUsdSdk/include/stage)
include_directories (lightUsdSdk/include/layer)
include_directories (lightUsdSdk/include/schema)

set (libraryPath "lightUsdSdk/lib")
link_directories(${libraryPath})

include_directories(install/source)

set(CMAKE_C_FLAGS_DEBUG "${CMAKE_C_FLAGS_DEBUG} /Zi /Od /MDd")
set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} /Zi /MD")
set(CMAKE_C_FLAGS_RELWITHDEBINFO "${CMAKE_C_FLAGS_RELWITHDEBINFO} /Zi /Od /MD")

set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} /Zi /Od /MDd")
set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /Zi /MD")
set(CMAKE_CXX_FLAGS_RELWITHDEBINFO "${CMAKE_CXX_FLAGS_RELWITHDEBINFO} /Zi /Od /MD")

add_executable(${projectName} ${CPP_SOURCE})

target_link_libraries(${projectName}
   	"psapi.lib"
	"lightusd_core.lib"
	"lightusd_core_c.lib"
	"lightusd_c_static.lib"
	"lightusd_obj_import.lib"
)
