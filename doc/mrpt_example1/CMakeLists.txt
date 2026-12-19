# Minimal example of a user program using MRPT. See README.md.
cmake_minimum_required(VERSION 3.16)
project(mrpt_example1 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Each MRPT library (module) is a CMake package. Find only those your code uses
# directly: their dependencies come along. List of modules:
#   https://docs.mrpt.org/reference/latest/modules.html
find_package(mrpt_poses REQUIRED)
find_package(mrpt_system REQUIRED)
message(STATUS "mrpt_poses_VERSION: ${mrpt_poses_VERSION}")

add_executable(mrpt_example1 test.cpp)
target_link_libraries(mrpt_example1 mrpt::mrpt_poses mrpt::mrpt_system)
