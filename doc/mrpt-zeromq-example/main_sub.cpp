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

// Receives the objects sent by mrpt_zmq_example_pub, whatever their type.

#include <mrpt/core/exceptions.h>
#include <mrpt/img/registerAllClasses.h>
#include <mrpt/poses/registerAllClasses.h>
#include <mrpt/serialization/zmq_serialization.h>
#include <zmq.h>

#include <cstddef>
#include <iostream>
#include <stdexcept>
#include <string>

int main()
{
  void* context = zmq_ctx_new();
  void* sub_sock = zmq_socket(context, ZMQ_SUB);
  int ret = 0;
  try
  {
    // Received objects can only be de-serialized if their classes are
    // registered. Do it explicitly, since this program does not use any other
    // symbol of these libraries, and the linker might drop them:
    mrpt::img::registerAllClasses_mrpt_img();
    mrpt::poses::registerAllClasses_mrpt_poses();

    std::cout << "Subscribing to server...\n";
    if (zmq_connect(sub_sock, "tcp://localhost:5555") != 0)
    {
      throw std::runtime_error(std::string("zmq_connect() failed: ") + zmq_strerror(zmq_errno()));
    }
    zmq_setsockopt(sub_sock, ZMQ_SUBSCRIBE, "", 0);  // Subscribe to everything.

    for (int i = 0; i < 10; i++)
    {
      std::cout << "Waiting for incoming packet #" << i << "... " << std::flush;
      std::size_t rx_len = 0;
      const auto obj =
          mrpt::serialization::mrpt_recv_from_zmq(sub_sock, false /* blocking call */, &rx_len);
      if (obj)
      {
        std::cout << "OK. Type: `" << obj->GetRuntimeClass()->className << "` (" << rx_len
                  << " bytes)\n";
      }
      else
      {
        std::cout << "failed!\n";
      }
    }

    // If the type of the next object is known in advance, it can be received
    // without dynamic memory allocation:
    //   mrpt::poses::CPose3D pose;
    //   mrpt::serialization::mrpt_recv_from_zmq_into(sub_sock, pose);
  }
  catch (const std::exception& e)
  {
    std::cerr << "**Exception**: " << mrpt::exception_to_str(e) << "\n";
    ret = 1;
  }
  zmq_close(sub_sock);
  zmq_ctx_destroy(context);
  return ret;
}
