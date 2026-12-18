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

/*-----------------------------------------------------------------------------
  APPLICATION: rawlog-grabber
  FILE: rawloggrabber_main.cpp
  AUTHOR: Jose Luis Blanco Claraco <joseluisblancoc@gmail.com>

  For instructions and details, see:
   https://docs.mrpt.org/reference/latest/page_app_rawlog-grabber.html
  -----------------------------------------------------------------------------*/

#include <mrpt/apps_cli/RawlogGrabberApp.h>

#include <iostream>

int main(int argc, char** argv)
{
  try
  {
    mrpt::apps::RawlogGrabberApp app;
    if (!app.initialize(argc, argv))
    {
      return 0;
    }
    app.run();

    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << mrpt::exception_to_str(e);
    mrpt::system::pause();
    return 1;
  }
}
