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

/** Unit tests for the interaction between the threads of the user and of wx. */

#include <gtest/gtest.h>
#include <mrpt/gui/config.h>

#include "gui_test_common.h"
#include "wx_thread_test_utils.h"

#if MRPT_HAS_WXWIDGETS

#include <mrpt/gui/CDisplayWindow.h>
#include <mrpt/gui/CDisplayWindow3D.h>
#include <mrpt/gui/CDisplayWindowPlots.h>
#include <mrpt/gui/WxSubsystem.h>
#include <mrpt/system/CObserver.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <future>
#include <memory>
#include <thread>
#include <type_traits>

using namespace mrpt::gui;
using namespace mrpt::test;
using namespace std::chrono_literals;

namespace
{
wxFrame* frameOf(CBaseGUIWindow& win) { return static_cast<wxFrame*>(win.getWxObject()); }

/** To be called from the wx thread. */
bool hasCrossCursor(const wxFrame& frame)
{
  for (const wxWindow* child : frame.GetChildren())
  {
    if (child->GetCursor().IsSameAs(*wxCROSS_CURSOR))
    {
      return true;
    }
  }
  return false;
}

/** wx deletes closed windows later on, when idle. Returns false on timeout. */
[[nodiscard]] bool waitUntilDeleted(const wxFrame* frame)
{
  bool exists = true;
  for (int i = 0; i < 100 && exists; i++)
  {
    if (!runInWxThread([&]() { exists = wxTopLevelWindows.Find(frame) != nullptr; }))
    {
      return false;
    }
    std::this_thread::sleep_for(20ms);
  }
  return !exists;
}

/** To be called from the wx thread. */
int countWindows()
{
  WxSubsystem::CWXMainFrame::notifyWindowCreation();
  return WxSubsystem::CWXMainFrame::notifyWindowDestruction();
}

/** Uses the window from its own key events. */
class KeyObserver : public mrpt::system::CObserver
{
 public:
  std::atomic_int key{0};

 protected:
  void OnEvent(const mrpt::system::mrptEvent& e) override
  {
    if (e.isOfType<mrptEventWindowChar>())
    {
      key = e.getAs<mrptEventWindowChar>()->source_object->getPushedKey();
    }
  }
};

/** Tries to keep the window open. */
class CloseVetoer : public mrpt::system::CObserver
{
 protected:
  void OnEvent(const mrpt::system::mrptEvent& e) override
  {
    if (e.isOfType<mrptEventWindowClosed>())
    {
      e.getAsNonConst<mrptEventWindowClosed>()->allow_close = false;
    }
  }
};

template <class WINDOW>
class WindowThreads : public ::testing::Test
{
};

using WindowTypes = ::testing::Types<CDisplayWindow, CDisplayWindow3D, CDisplayWindowPlots>;
TYPED_TEST_SUITE(WindowThreads, WindowTypes);
}  // namespace

TYPED_TEST(WindowThreads, cursor_is_changed_from_the_wx_thread)
{
  SKIP_IF_NO_GUI();

  TypeParam win("unit test cursor", 200, 150);

  // Keep the wx thread busy while changing the cursor:
  std::promise<void> started;
  std::promise<void> cursorSet;
  bool crossTooEarly = false;
  auto busy = postToWxThread(
      [&]()
      {
        started.set_value();
        cursorSet.get_future().wait_for(MAX_WAIT);
        crossTooEarly = hasCrossCursor(*frameOf(win));
      });
  started.get_future().wait();
  win.setCursorCross(true);
  cursorSet.set_value();
  busy.wait();
  EXPECT_FALSE(crossTooEarly);

  bool isCross = false;
  ASSERT_TRUE(runInWxThread([&]() { isCross = hasCrossCursor(*frameOf(win)); }));
  EXPECT_TRUE(isCross);

  win.setCursorCross(false);
  ASSERT_TRUE(runInWxThread([&]() { isCross = hasCrossCursor(*frameOf(win)); }));
  EXPECT_FALSE(isCross);
}

TYPED_TEST(WindowThreads, key_handlers_can_use_the_window)
{
  SKIP_IF_NO_GUI();

  TypeParam win("unit test keys", 200, 150);
  KeyObserver observer;
  observer.observeBegin(win);

  ASSERT_TRUE(runInWxThread(
      [&]()
      {
        wxKeyEvent ev(wxEVT_CHAR);
        ev.m_keyCode = 'a';
        frameOf(win)->GetEventHandler()->ProcessEvent(ev);
      }));

  EXPECT_EQ(observer.key, 'a');
  EXPECT_FALSE(win.keyHit());
}

TYPED_TEST(WindowThreads, observers_can_only_veto_closing_by_the_user)
{
  SKIP_IF_NO_GUI();

  CloseVetoer observer;
  auto win = std::make_unique<TypeParam>("unit test veto", 200, 150);
  observer.observeBegin(*win);

  ASSERT_TRUE(runInWxThread([&]() { frameOf(*win)->Close(); }));
  EXPECT_TRUE(win->isOpen());

  // The window must not outlive its object:
  const auto t0 = std::chrono::steady_clock::now();
  win.reset();
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 3s);
}

TYPED_TEST(WindowThreads, pending_requests_are_discarded_with_the_window)
{
  SKIP_IF_NO_GUI();

  auto win = std::make_unique<TypeParam>("unit test pending", 200, 150);

  // The user closes the window while there are requests in the queue, and the
  // object is destroyed before the wx thread can process them:
  std::promise<void> started;
  std::promise<void> requestsSent;
  std::promise<void> objectDestroyed;
  auto busy = postToWxThread(
      [&]()
      {
        started.set_value();
        requestsSent.get_future().wait_for(MAX_WAIT);
        frameOf(*win)->Close();
        objectDestroyed.get_future().wait_for(MAX_WAIT);
      });
  started.get_future().wait();

  auto executed = std::make_shared<std::atomic_bool>(false);
  if constexpr (std::is_same_v<TypeParam, CDisplayWindow3D>)
  {
    win->sendFunctionToRunOnGUIThread([executed]() { *executed = true; });
  }
  win->setWindowTitle("renamed");
  win->setCursorCross(true);
  requestsSent.set_value();

  while (win->isOpen())
  {
    std::this_thread::sleep_for(1ms);
  }
  win.reset();
  objectDestroyed.set_value();
  busy.wait();

  ASSERT_TRUE(runInWxThread([]() {}));
  EXPECT_FALSE(*executed);
}

TEST(WindowThreads3D, destruction_waits_for_the_running_request)
{
  SKIP_IF_NO_GUI();

  auto win = std::make_unique<CDisplayWindow3D>("unit test running", 200, 150);

  // The user closes the window, and the object is destroyed, while the wx thread
  // is still running a function sent by that window:
  std::atomic_bool finished{false};
  win->sendFunctionToRunOnGUIThread(
      [&]()
      {
        frameOf(*win)->Close();
        std::this_thread::sleep_for(500ms);
        finished = true;
      });
  while (win->isOpen())
  {
    std::this_thread::sleep_for(1ms);
  }
  win.reset();
  EXPECT_TRUE(finished);
  EXPECT_TRUE(runInWxThread([]() {}));
}

#ifndef _WIN32  // setenv()
TYPED_TEST(WindowThreads, windows_are_closed_even_if_the_wx_thread_is_late)
{
  SKIP_IF_NO_GUI();

  auto win = std::make_unique<TypeParam>("unit test late", 200, 150);
  const wxFrame* frame = frameOf(*win);

  // Destroy the object while the wx thread is busy for longer than the timeout:
  std::promise<void> started;
  std::promise<void> objectDestroyed;
  auto busy = postToWxThread(
      [&]()
      {
        started.set_value();
        objectDestroyed.get_future().wait_for(MAX_WAIT);
      });
  started.get_future().wait();

  ::setenv("MRPT_WXSUBSYS_TIMEOUT_MS", "100", 1);
  win.reset();
  ::unsetenv("MRPT_WXSUBSYS_TIMEOUT_MS");
  objectDestroyed.set_value();
  busy.wait();

  EXPECT_TRUE(waitUntilDeleted(frame));
}
#endif

TYPED_TEST(WindowThreads, late_close_requests_are_ignored_if_already_closed)
{
  SKIP_IF_NO_GUI();

  TypeParam win("unit test closed twice", 200, 150);
  wxFrame* frame = frameOf(win);

  const auto sendCloseRequest = [ptr = win.getWxObject()]()
  {
    auto req = std::make_unique<WxSubsystem::TRequestToWxMainThread>();
    req->OPCODE = std::is_same_v<TypeParam, CDisplayWindow> ? WxSubsystem::OpCode::WIN2D_DESTROY
                  : std::is_same_v<TypeParam, CDisplayWindow3D>
                      ? WxSubsystem::OpCode::WIN3D_DESTROY
                      : WxSubsystem::OpCode::PLOTS_DESTROY;
    req->voidPtr = ptr;
    WxSubsystem::PushPendingWxRequest(std::move(req));
  };

  // Closed, but not deleted yet:
  int numBefore = 0;
  ASSERT_TRUE(runInWxThread(
      [&]()
      {
        numBefore = countWindows();
        frame->Close();
        sendCloseRequest();
      }));
  int numAfter = 0;
  ASSERT_TRUE(runInWxThread([&]() { numAfter = countWindows(); }));
  EXPECT_EQ(numAfter, numBefore - 1);

  // Already deleted:
  ASSERT_TRUE(waitUntilDeleted(frame));
  sendCloseRequest();
  ASSERT_TRUE(runInWxThread([&]() { numAfter = countWindows(); }));
  EXPECT_EQ(numAfter, numBefore - 1);
}

TYPED_TEST(WindowThreads, closed_windows_can_still_be_used)
{
  SKIP_IF_NO_GUI();

  TypeParam win("unit test closed", 200, 150);
  ASSERT_TRUE(runInWxThread([&]() { frameOf(win)->Close(); }));
  EXPECT_FALSE(win.isOpen());

  if constexpr (std::is_same_v<TypeParam, CDisplayWindow>)
  {
    win.showImage(mrpt::img::CImage(32, 32, mrpt::img::CH_RGB));
  }
  if constexpr (std::is_same_v<TypeParam, CDisplayWindow3D>)
  {
    win.setCameraZoom(10.0f);
    EXPECT_FALSE(win.is_GL_context_created());
  }
  win.setCursorCross(true);
  EXPECT_FALSE(win.getLastMousePosition().has_value());
  EXPECT_TRUE(runInWxThread([]() {}));
}

#endif
