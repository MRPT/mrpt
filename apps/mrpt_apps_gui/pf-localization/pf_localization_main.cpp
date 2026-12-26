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

/*---------------------------------------------------------------
  APPLICATION: Particle Filter (Global) Localization Demo
  FILE: pf_localization_main.cpp
  AUTHOR: Jose Luis Blanco Claraco <joseluisblancoc@gmail.com>

  For instructions and more:
   https://docs.mrpt.org/reference/latest/page_app_pf-localization.html
  ---------------------------------------------------------------*/

#include <mrpt/apps_gui/MonteCarloLocalization_App.h>

#include <iostream>

int main(int argc, char** argv)
{
  try
  {
    mrpt::apps::MonteCarloLocalization_Rawlog app;

    if (const auto exitCode = app.checkUsage(argc, argv); exitCode.has_value())
    {
      return *exitCode;
    }

    app.initialize(argc, argv);
    app.run();

    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << mrpt::exception_to_str(e);
    return 1;
  }
}
