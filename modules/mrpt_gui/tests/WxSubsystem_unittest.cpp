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

/** Unit tests for the end of the wx thread at program exit. */

#include <gtest/gtest.h>
#include <mrpt/gui/config.h>

#include "gui_test_common.h"

// Windows ends all other threads by itself before unloading the DLLs.
#if MRPT_HAS_WXWIDGETS && GTEST_HAS_DEATH_TEST && !defined(_WIN32)

#include <mrpt/gui/CDisplayWindow3D.h>
#include <mrpt/gui/WxSubsystem.h>

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <thread>

namespace
{
/** Closes the last window and exits while the wx thread is still working. */
[[noreturn]] void exitWithBusyWxThread()
{
  using namespace mrpt::gui;

  {
    CDisplayWindow3D win("unit test exit", 320, 240);
  }

  auto req = std::make_unique<WxSubsystem::TRequestToWxMainThread>();
  req->OPCODE = WxSubsystem::OpCode::RUN_USER_FUNCTION;
  req->userFunction = []
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    std::cerr << "wx thread: work done\n";
  };
  WxSubsystem::PushPendingWxRequest(std::move(req));

  std::exit(0);
}
}  // namespace

TEST(WxSubsystemDeathTest, exit_waits_for_the_wx_thread)
{
  SKIP_IF_NO_GUI();

  // Run it in a new process, since this one may already have other threads:
  testing::FLAGS_gtest_death_test_style = "threadsafe";

  EXPECT_EXIT(exitWithBusyWxThread(), testing::ExitedWithCode(0), "wx thread: work done");
}

#endif
