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

#include <mrpt/core/get_env.h>
#include <mrpt/core/lock_helper.h>
#include <mrpt/gui/CBaseGUIWindow.h>
#include <mrpt/gui/WxSubsystem.h>
#include <mrpt/system/os.h>

#include <iostream>

using namespace mrpt;
using namespace mrpt::gui;
using namespace mrpt::system;
using namespace std;

#if MRPT_HAS_WXWIDGETS
namespace
{
/** The maximum time to wait for the wx thread. It can be changed with the
 * environment variable MRPT_WXSUBSYS_TIMEOUT_MS. */
std::chrono::milliseconds maxWaitForWx()
{
#ifdef _DEBUG
  constexpr int defaultMs = 30000;
#else
  constexpr int defaultMs = 6000;
#endif
  return std::chrono::milliseconds(mrpt::get_env<int>("MRPT_WXSUBSYS_TIMEOUT_MS", defaultMs));
}
}  // namespace
#endif

/*---------------------------------------------------------------
          Ctor
 ---------------------------------------------------------------*/
CBaseGUIWindow::CBaseGUIWindow(
    void* winobj_voidptr,
    uint16_t CMD_CREATE_WIN,
    uint16_t CMD_DESTROY_WIN,
    std::string initial_caption) :
    m_CMD_CREATE_WIN(CMD_CREATE_WIN),
    m_CMD_DESTROY_WIN(CMD_DESTROY_WIN),
    m_winobj_voidptr(winobj_voidptr),
    m_caption(std::move(initial_caption))
{
}

/*---------------------------------------------------------------
          Create the wx Window
 ---------------------------------------------------------------*/
void CBaseGUIWindow::createWxWindow(
    [[maybe_unused]] unsigned int initialWidth, [[maybe_unused]] unsigned int initialHeight)
{
  MRPT_START
#if MRPT_HAS_WXWIDGETS
  // Create the main wxThread:
  // -------------------------------
  if (!WxSubsystem::CreateOneInstanceMainThread())
  {
    return;  // Error!
  }

  // Create window:
  auto REQ = std::make_unique<WxSubsystem::TRequestToWxMainThread>();
  REQ->source2D = static_cast<gui::CDisplayWindow*>(m_winobj_voidptr);
  REQ->source3D = static_cast<gui::CDisplayWindow3D*>(m_winobj_voidptr);
  REQ->sourcePlots = static_cast<gui::CDisplayWindowPlots*>(m_winobj_voidptr);
  REQ->str = m_caption;
  REQ->OPCODE = static_cast<WxSubsystem::OpCode>(m_CMD_CREATE_WIN);
  REQ->voidPtr = static_cast<void*>(m_hwnd.getPtrToPtr());
  REQ->x = initialWidth;
  REQ->y = initialHeight;

  WxSubsystem::PushPendingWxRequest(std::move(REQ));

  // Wait for the window to realize and signal it's alive:
  if (!WxSubsystem::isConsoleApp())
  {
    std::this_thread::sleep_for(20ms);  // Force at least 1-2 timer ticks for processing the event:
    wxApp::GetInstance()->Yield(true);
  }
  auto future = m_threadReady.get_future();
  if (future.wait_for(maxWaitForWx()) == std::future_status::timeout)
  {
    cerr << "[CBaseGUIWindow::ctor] Timeout waiting window creation."
         << "\n";
  }
#else
  THROW_EXCEPTION("MRPT compiled without wxWidgets!");
#endif
  MRPT_END
}

/*---------------------------------------------------------------
          Dtor
 ---------------------------------------------------------------*/
CBaseGUIWindow::~CBaseGUIWindow() = default;
/*---------------------------------------------------------------
        destroyWxWindow
 ---------------------------------------------------------------*/
void CBaseGUIWindow::destroyWxWindow()
{
  MRPT_START
#if MRPT_HAS_WXWIDGETS
  // Send close request:
  if (isOpen())
  {
    auto REQ = std::make_unique<WxSubsystem::TRequestToWxMainThread>();
    REQ->OPCODE = static_cast<WxSubsystem::OpCode>(m_CMD_DESTROY_WIN);
    REQ->source2D = static_cast<gui::CDisplayWindow*>(m_winobj_voidptr);
    REQ->source3D = static_cast<gui::CDisplayWindow3D*>(m_winobj_voidptr);
    REQ->sourcePlots = static_cast<gui::CDisplayWindowPlots*>(m_winobj_voidptr);

    WxSubsystem::PushPendingWxRequest(std::move(REQ));

    // Wait until the thread ends:
    if (!WxSubsystem::isConsoleApp())
    {
      std::this_thread::sleep_for(20ms);  // Force at least 1-2 timer
      // ticks for processing the
      // event:
      wxApp::GetInstance()->Yield(true);
    }
    if (m_windowDestroyed.get_future().wait_for(maxWaitForWx()) == std::future_status::timeout)
    {
      cerr << "[CBaseGUIWindow::dtor] Timeout waiting window destruction."
           << "\n";
    }
  }
  // There may be requests sent just before the user closed the window:
  WxSubsystem::DiscardPendingWxRequests(m_winobj_voidptr, maxWaitForWx());

  // If the wx thread was too busy, it must close the window without this object:
  if (void* win = getWxObject(); win != nullptr)
  {
    auto REQ = std::make_unique<WxSubsystem::TRequestToWxMainThread>();
    REQ->OPCODE = static_cast<WxSubsystem::OpCode>(m_CMD_DESTROY_WIN);
    REQ->voidPtr = win;
    WxSubsystem::PushPendingWxRequest(std::move(REQ));
  }
  WxSubsystem::waitWxShutdownsIfNoWindows();
#endif
  MRPT_END
}

void* CBaseGUIWindow::getWxObject()
{
  auto lck = mrpt::lockHelper(m_mtx);
  return m_hwnd.get();
}

void CBaseGUIWindow::notifyChildWindowDestruction()
{
  // Both under the lock, since this object may be deleted right after it:
  auto lck = mrpt::lockHelper(m_mtx);
  m_hwnd = nullptr;
  m_windowDestroyed.set_value();
}

int CBaseGUIWindow::waitForKey(bool ignoreControlKeys, mrptKeyModifier* out_pushModifier)
{
  int k = 0;
  if (out_pushModifier)
  {
    *out_pushModifier = MRPTKMOD_NONE;
  }

  {
    auto lck = mrpt::lockHelper(m_mtx);
    m_keyPushed = false;
  }

  for (;;)
  {
    if (os::kbhit())
    {
      k = os::getch();
      return k;
    }

    auto lck = mrpt::lockHelper(m_mtx);
    if (m_keyPushed)
    {
      k = m_keyPushedCode;
      m_keyPushed = false;
      if (m_keyPushedCode < 256 || !ignoreControlKeys)
      {
        if (out_pushModifier)
        {
          *out_pushModifier = m_keyPushedModifier;
        }
        return k;
      }
      // Ignore and keep waiting
    }
    lck.unlock();

    std::this_thread::sleep_for(10ms);
    // Are we still alive?
    if (!isOpen())
    {
      return 0;
    }
  }
}

/*---------------------------------------------------------------
          getPushedKey
 ---------------------------------------------------------------*/
int CBaseGUIWindow::getPushedKey(mrptKeyModifier* out_pushModifier)
{
  auto lck = mrpt::lockHelper(m_mtx);

  if (out_pushModifier)
  {
    *out_pushModifier = MRPTKMOD_NONE;
  }

  if (!m_keyPushed)
  {
    return 0;
  }

  int k = m_keyPushedCode;
  m_keyPushed = false;
  if (out_pushModifier)
  {
    *out_pushModifier = m_keyPushedModifier;
  }
  return k;
}

bool CBaseGUIWindow::isOpen() { return getWxObject() != nullptr; }

void CBaseGUIWindow::notifySemThreadReady() { m_threadReady.set_value(); }
