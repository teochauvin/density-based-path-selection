cmake_minimum_required(VERSION 3.18)
project(visibility LANGUAGES CXX)

# Tell CMake to look in Conda include paths first
set(CMAKE_PREFIX_PATH $ENV{CONDA_PREFIX})

find_package(CGAL REQUIRED)
find_package(pybind11 REQUIRED)

pybind11_add_module(visibility visibility.cpp)
target_link_libraries(visibility PRIVATE CGAL::CGAL)
