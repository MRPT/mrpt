# ------------------------------------------------------------------------------
#        Mobile Robot Programming Toolkit (MRPT)
#
# Copyright (c) 2005-2026, Individual contributors, see AUTHORS file
# See: https://www.mrpt.org/Authors - All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause
# ------------------------------------------------------------------------------
# Example of sending and receiving MRPT objects through ZeroMQ sockets, with
# the header-only functions of <mrpt/serialization/zmq_serialization.h>.
cmake_minimum_required(VERSION 3.16)
project(mrpt_zeromq_example LANGUAGES CXX)

find_package(mrpt_img REQUIRED)
find_package(mrpt_io REQUIRED)
find_package(mrpt_poses REQUIRED)

# libzmq (e.g. "sudo apt install libzmq3-dev"):
find_path(ZMQ_INCLUDE_DIR zmq.h)
find_library(ZMQ_LIBRARY NAMES zmq libzmq)
if (NOT ZMQ_INCLUDE_DIR OR NOT ZMQ_LIBRARY)
  message(FATAL_ERROR "libzmq not found")
endif()

foreach(name pub sub)
  add_executable(mrpt_zmq_example_${name} main_${name}.cpp)
  target_include_directories(mrpt_zmq_example_${name} PRIVATE ${ZMQ_INCLUDE_DIR})
  target_link_libraries(mrpt_zmq_example_${name}
    mrpt::mrpt_img mrpt::mrpt_io mrpt::mrpt_poses ${ZMQ_LIBRARY})
endforeach()
