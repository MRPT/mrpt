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
#include <mutex>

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

/** Runs a function in the wx thread. Returns false on timeout: the function will
 * not be run after that, so it can safely use local variables of the caller. */
[[nodiscard]] inline bool runInWxThread(const std::function<void()>& f)
{
  struct State
  {
    std::mutex mtx;
    bool canceled = false;
  };
  auto state = std::make_shared<State>();

  auto done = postToWxThread(
      [f, state]()
      {
        std::lock_guard<std::mutex> lck(state->mtx);
        if (!state->canceled)
        {
          f();
        }
      });
  if (done.wait_for(MAX_WAIT) == std::future_status::ready)
  {
    return true;
  }
  std::lock_guard<std::mutex> lck(state->mtx);
  state->canceled = true;
  return false;
}
}  // namespace mrpt::test

#endif
