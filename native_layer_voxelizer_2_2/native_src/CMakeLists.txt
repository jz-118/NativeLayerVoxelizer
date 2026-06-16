cmake_minimum_required(VERSION 3.22)
project(NativeLayerVoxelizer_2_2 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(VOXELIZER_USE_CGAL "Use CGAL constrained Delaunay triangulation for contour layers" ON)

add_executable(voxelizer_cli src/voxelizer_cli.cpp)
target_compile_definitions(voxelizer_cli PRIVATE VOXELIZER_NATIVE_VERSION="2.2.0")

if(VOXELIZER_USE_CGAL)
    find_package(CGAL CONFIG REQUIRED)
    target_compile_definitions(voxelizer_cli PRIVATE VOXELIZER_USE_CGAL=1)
    target_link_libraries(voxelizer_cli PRIVATE CGAL::CGAL)
endif()

if(MSVC)
    target_compile_options(voxelizer_cli PRIVATE /O2 /permissive- /W4)
else()
    target_compile_options(voxelizer_cli PRIVATE -O3 -Wall -Wextra)
endif()

set_target_properties(voxelizer_cli PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
)
