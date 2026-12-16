cmake_minimum_required(VERSION 3.18)
project(raystar_py LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_PREFIX_PATH $ENV{CONDA_PREFIX})

# find_package(CGAL REQUIRED COMPONENTS Core) 
find_package(pybind11 REQUIRED)

file(GLOB SOURCES "src/*.cpp" "bindings.cpp")

pybind11_add_module(raystar_py ${SOURCES})

target_include_directories(raystar_py PRIVATE "include" "src")

# target_link_libraries(raystar_py PRIVATE CGAL::CGAL CGAL::CGAL_Core)

target_compile_options(raystar_py PRIVATE -O3 -frounding-math)



# performances monitoring 
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

target_compile_options(raystar_py PRIVATE 
    $<$<CONFIG:RelWithDebInfo>:-g -fno-omit-frame-pointer>
    $<$<CONFIG:Release>:-O3>
    -frounding-math
)



# COMPILE 


# mkdir build && cd build
# cmake -DCMAKE_BUILD_TYPE=RelWithDebInfo ..
# make

# valgrind --tool=callgrind --simulate-cache=yes python3 example3.py
