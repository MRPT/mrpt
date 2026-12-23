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

/** Helpers to run code in the wx thread from unit tests. */

#pragma once

#include <mrpt/gui/config.h>

#if MRPT_HAS_WXWIDGETS

#include <mrpt/gui/WxSubsystem.h>

#include <chrono>
#include <functional>
#include <future>
#include <memory>

namespace mrpt::test
{
constexpr auto MAX_WAIT = std::chrono::seconds(5);

/** Queues a function to be run in the wx thread. */
inline std::future<void> postToWxThread(const std::function<void()>& f)
{
  auto done = std::make_shared<std::promise<void>>();

  auto req = std::make_unique<mrpt::gui::WxSubsystem::TRequestToWxMainThread>();
  req->OPCODE = mrpt::gui::WxSubsystem::OpCode::RUN_USER_FUNCTION;
  req->userFunction = [f, done]()
  {
    f();
    done->set_value();
  };
  mrpt::gui::WxSubsystem::PushPendingWxRequest(std::move(req));

  return done->get_future();
}

/** Runs a function in the wx thread. Returns false on timeout. */
[[nodiscard]] inline bool runInWxThread(const std::function<void()>& f)
{
  return postToWxThread(f).wait_for(MAX_WAIT) == std::future_status::ready;
}
}  // namespace mrpt::test

#endif
