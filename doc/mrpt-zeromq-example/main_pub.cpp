/*                    _
                     | |    Mobile Robot Programming Toolkit (MRPT)
 _ __ ___  _ __ _ __ | |_
| '_ ` _ \| '__| '_ \| __|          https://www.mrpt.org/
| | | | | | |  | |_) | |_
|_| |_| |_|_|  | .__/ \__|     https://github.com/MRPT/mrpt/
               | |
               |_|

 Copyright (c) 2005-2026, Individual contributors, see AUTHORS file
 See: https://www.mrpt.org/Authors - All rights reserved.
 SPDX-License-Identifier: BSD-3-Clause
*/

// Publishes a pose and an image through a ZMQ PUB socket, a few times per
// second. Run mrpt_zmq_example_sub to receive them.

#include <mrpt/core/bits_math.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/img/CImage.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/serialization/zmq_serialization.h>
#include <zmq.h>

#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

int main()
{
  using namespace std::chrono_literals;

  void* context = zmq_ctx_new();
  void* pub_sock = zmq_socket(context, ZMQ_PUB);
  int ret = 0;
  try
  {
    std::cout << "Starting publisher...\n";
    if (zmq_bind(pub_sock, "tcp://*:5555") != 0)
    {
      throw std::runtime_error(std::string("zmq_bind() failed: ") + zmq_strerror(zmq_errno()));
    }

    const mrpt::poses::CPose3D my_pose(
        0.5, 0.5, 1.5, mrpt::DEG2RAD(-90.0), mrpt::DEG2RAD(0.0), mrpt::DEG2RAD(-90.0));
    mrpt::img::CImage my_img(800, 600, mrpt::img::CH_RGB);
    my_img.filledRectangle({0, 0}, {799, 599}, mrpt::img::TColor(0x40, 0x80, 0xc0));

    for (int i = 0; i < 100; i++)
    {
      std::cout << "Publishing pose...\n";
      mrpt::serialization::mrpt_send_to_zmq(pub_sock, my_pose);
      std::this_thread::sleep_for(100ms);

      std::cout << "Publishing image...\n";
      mrpt::serialization::mrpt_send_to_zmq(pub_sock, my_img, 0 /* max_packet_len: 0=no max */);
      std::this_thread::sleep_for(100ms);
    }
  }
  catch (const std::exception& e)
  {
    std::cerr << "**Exception**: " << mrpt::exception_to_str(e) << "\n";
    ret = 1;
  }
  zmq_close(pub_sock);
  zmq_ctx_destroy(context);
  return ret;
}
