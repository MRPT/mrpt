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

#include <mrpt/core/lock_helper.h>
#include <mrpt/gui/CDisplayWindow3D.h>
#include <mrpt/gui/WxSubsystem.h>
#include <mrpt/gui/WxUtils.h>
#include <mrpt/gui/config.h>
#include <mrpt/img/CImage.h>
#include <mrpt/opengl/config.h>  // MRPT_HAS_OPENGL
#include <mrpt/system/CTicTac.h>

#if MRPT_HAS_OPENGL
#ifdef _WIN32
// Windows:
#include <windows.h>
#endif

#ifdef __APPLE__
#include <OpenGL/gl.h>
#else
#include <GL/gl.h>
#endif
#endif

using namespace mrpt;
using namespace mrpt::gui;
using namespace mrpt::viz;
using namespace mrpt::math;
using namespace mrpt::img;
using namespace std;

#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL

#if !wxUSE_GLCANVAS
#error "OpenGL required: set wxUSE_GLCANVAS to 1 and rebuild wxWidgets"
#endif

#include <mrpt/gui/CWxGLCanvasBase.h>

namespace mrpt::gui
{
class CMyGLCanvas_DisplayWindow3D : public mrpt::gui::CWxGLCanvasBase
{
 public:
  CMyGLCanvas_DisplayWindow3D(
      CDisplayWindow3D* win3D,
      wxWindow* parent,
      wxWindowID id = wxID_ANY,
      const wxPoint& pos = wxDefaultPosition,
      const wxSize& size = wxDefaultSize,
      long style = 0,
      const wxString& name = _T("CMyGLCanvas_DisplayWindow3D"));

  ~CMyGLCanvas_DisplayWindow3D() override;

  CDisplayWindow3D* m_win3D = nullptr;

  void OnCharCustom(wxKeyEvent& event) override;
  void OnMouseDown(wxMouseEvent& event);
  void OnMouseMove(wxMouseEvent& event);

  void OnPreRender() override;
  void OnPostRender() override;
  void OnPostRenderSwapBuffers(double At, wxPaintDC& dc) override;

  static void display3D_processKeyEvent(CDisplayWindow3D* m_win3D, wxKeyEvent& ev);
};
}  // namespace mrpt::gui

CMyGLCanvas_DisplayWindow3D::CMyGLCanvas_DisplayWindow3D(
    CDisplayWindow3D* win3D,
    wxWindow* parent,
    wxWindowID id,
    const wxPoint& pos,
    const wxSize& size,
    long style,
    const wxString& name) :
    CWxGLCanvasBase(parent, id, pos, size, style, name), m_win3D(win3D)
{
  using Me = CMyGLCanvas_DisplayWindow3D;

  this->Bind(wxEVT_CHAR, &Me::OnCharCustom, this);
  this->Bind(wxEVT_CHAR_HOOK, &Me::OnCharCustom, this);

  this->Bind(wxEVT_LEFT_DOWN, &Me::OnMouseDown, this);
  this->Bind(wxEVT_MIDDLE_DOWN, &Me::OnMouseDown, this);
  this->Bind(wxEVT_RIGHT_DOWN, &Me::OnMouseDown, this);

  this->Bind(wxEVT_MOTION, &Me::OnMouseMove, this);
}

void CMyGLCanvas_DisplayWindow3D::display3D_processKeyEvent(
    CDisplayWindow3D* m_win3D, wxKeyEvent& ev)
{
  if (m_win3D == nullptr)
  {
    return;
  }

  if (ev.AltDown() && ev.GetKeyCode() == MRPTK_RETURN)
  {
    if (mrpt::system::timeDifference(m_win3D->m_lastFullScreen, mrpt::Clock::now()) > 0.2)
    {
      m_win3D->m_lastFullScreen = mrpt::Clock::now();
      auto* win = static_cast<C3DWindowDialog*>(m_win3D->m_hwnd.get());
      if (win != nullptr)
      {
        win->ShowFullScreen(!win->IsFullScreen());
      }
    }
    // Alt+Enter: Don't notify on this key stroke, since if we're
    // switching to fullscreen
    //  and the user is waiting for a key to close the window, a runtime
    //  crash will occur,
    //  so return now:
    return;
  }

  const int code = ev.GetKeyCode();
  const mrptKeyModifier mod = mrpt::gui::keyEventToMrptKeyModifier(ev);

  {
    auto lck = mrpt::lockHelper(m_win3D->m_mtx);
    m_win3D->m_keyPushedCode = code;
    m_win3D->m_keyPushedModifier = mod;
    m_win3D->m_keyPushed = true;
  }

  // Send the event:
  try
  {
    m_win3D->publishEvent(mrptEventWindowChar(m_win3D, code, mod));
  }
  catch (const std::exception& e)
  {
    std::cerr << "[CMyGLCanvas_DisplayWindow3D::OnCharCustom] Exception: " << e.what() << "\n";
  }
}

void CMyGLCanvas_DisplayWindow3D::OnCharCustom(wxKeyEvent& ev)
{
  CMyGLCanvas_DisplayWindow3D::display3D_processKeyEvent(m_win3D, ev);
}

void CMyGLCanvas_DisplayWindow3D::OnMouseDown(wxMouseEvent& event)
{
  // Send the event:
  if (m_win3D && m_win3D->hasSubscribers())
  {
    try
    {
      m_win3D->publishEvent(mrptEventMouseDown(
          m_win3D, TPixelCoord(event.GetX(), event.GetY()), event.LeftDown(), event.RightDown()));
    }
    catch (const std::exception& e)
    {
      std::cerr << "[CMyGLCanvas_DisplayWindow3D::OnMouseDown] Exception: " << e.what() << "\n";
    }
  }

  event.Skip();  // so it's processed by the wx system!
}

void CMyGLCanvas_DisplayWindow3D::OnMouseMove(wxMouseEvent& event)
{
  // Send the event:
  if (m_win3D && m_win3D->hasSubscribers())
  {
    try
    {
      m_win3D->publishEvent(mrptEventMouseMove(
          m_win3D, TPixelCoord(event.GetX(), event.GetY()), event.LeftDown(), event.RightDown()));
    }
    catch (const std::exception& e)
    {
      std::cerr << "[CMyGLCanvas_DisplayWindow3D::OnMouseMove] Exception: " << e.what() << "\n";
    }
  }

  event.Skip();  // so it's processed by the wx system!
}

CMyGLCanvas_DisplayWindow3D::~CMyGLCanvas_DisplayWindow3D()
{
  // OpenGL resource cleanup is handled by CGlCanvasBase destructor
  // (which clears the CompiledScene).
}

void CMyGLCanvas_DisplayWindow3D::OnPreRender()
{
  auto& openGLSceneRef = getOpenGLSceneRef();
  if (openGLSceneRef)
  {
    openGLSceneRef.reset();
  }

  if (!m_win3D)
  {
    return;
  }

  Scene::Ptr& ptrScene = m_win3D->get3DSceneAndLock();
  if (ptrScene)
  {
    openGLSceneRef = ptrScene;
  }
}

void CMyGLCanvas_DisplayWindow3D::OnPostRender()
{
  if (m_win3D)
  {
    m_win3D->unlockAccess3DScene();
  }
}

void CMyGLCanvas_DisplayWindow3D::OnPostRenderSwapBuffers(double At, wxPaintDC& dc)
{
  if (m_win3D)
  {
    m_win3D->internal_setRenderingFPS(At > 0 ? 1.0 / At : 1e9);
  }

  // If we are requested to do so, grab images to disk as they are rendered:
  string grabFile;
  if (m_win3D) grabFile = m_win3D->grabImageGetNextFile();
  if (m_win3D && (!grabFile.empty() || m_win3D->isCapturingImgs()))
  {
    int w, h;
    dc.GetSize(&w, &h);

    // Save image directly from OpenGL - It could also use 4 channels and
    // save with GL_BGRA_EXT
    auto frame = CImage::Create(w, h, mrpt::img::CH_RGB);

    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glPixelStorei(GL_PACK_ROW_LENGTH, 0);

    glReadBuffer(GL_FRONT);
    glReadPixels(0, 0, w, h, GL_BGR_EXT, GL_UNSIGNED_BYTE, frame->ptrLine<uint8_t>(0));
    frame->flipVertical();

    if (!grabFile.empty())
    {
      bool savedOk = frame->saveToFile(grabFile);
      if (!savedOk)
      {
        std::cerr << "[CMyGLCanvas_DisplayWindow3D] Error saving "
                     "screenshot to "
                  << grabFile << "\n";
      }

      m_win3D->internal_emitGrabImageEvent(grabFile);
    }

    if (m_win3D->isCapturingImgs())
    {
      {
        std::lock_guard<std::mutex> lock(m_win3D->m_last_captured_img_cs);
        m_win3D->m_last_captured_img = frame;
        frame.reset();
      }
    }
  }
}

#endif  // Wx + OpenGL

#if MRPT_HAS_WXWIDGETS

BEGIN_EVENT_TABLE(C3DWindowDialog, wxFrame)

END_EVENT_TABLE()

const wxWindowID C3DWindowDialog::ID_MENUITEM1 = wxNewId();
const wxWindowID C3DWindowDialog::ID_MENUITEM2 = wxNewId();

C3DWindowDialog::C3DWindowDialog(
    CDisplayWindow3D* win3D,
    WxSubsystem::CWXMainFrame* parent,
    wxWindowID id,
    const std::string& caption,
    wxSize initialSize) :
    m_win3D(win3D), m_mainFrame(parent)
{
#if MRPT_HAS_OPENGL

  Create(
      parent, id, caption.c_str(), wxDefaultPosition, initialSize, wxDEFAULT_FRAME_STYLE, _T("id"));

  wxIcon FrameIcon;
  FrameIcon.CopyFromBitmap(mrpt::gui::WxSubsystem::GetMRPTDefaultIcon());
  SetIcon(FrameIcon);

  // Create the wxCanvas object:
  m_canvas =
      new CMyGLCanvas_DisplayWindow3D(win3D, this, wxID_ANY, wxDefaultPosition, wxDefaultSize);

  // Events:
  this->Bind(wxEVT_CLOSE_WINDOW, &C3DWindowDialog::OnClose, this);
  this->Bind(wxEVT_MENU, &C3DWindowDialog::OnMenuClose, this, ID_MENUITEM1);
  this->Bind(wxEVT_MENU, &C3DWindowDialog::OnMenuAbout, this, ID_MENUITEM2);
  this->Bind(wxEVT_CHAR, &C3DWindowDialog::OnChar, this);
  this->Bind(wxEVT_SIZE, &C3DWindowDialog::OnResize, this);

  // Increment number of windows:
  // int winCount =
  WxSubsystem::CWXMainFrame::notifyWindowCreation();
// std::cout << "[C3DWindowDialog] Notifying new window: " << winCount << "\n";
#else
  THROW_EXCEPTION("MRPT was compiled without OpenGL support");
#endif
  // this->Iconize(false);
}

void C3DWindowDialog::forgetUserWindow()
{
  if (m_win3D == nullptr)
  {
    return;  // Already done
  }
  m_win3D = nullptr;
#if MRPT_HAS_OPENGL
  m_canvas->m_win3D = nullptr;
#endif

  // Decrement number of windows:
  WxSubsystem::CWXMainFrame::notifyWindowDestruction();
}

// OnClose event:
void C3DWindowDialog::OnClose(wxCloseEvent& event)
{
  if (!m_win3D)
  {
    event.Skip();
    return;  // Already closed, waiting for wx to delete it.
  }

  // Send the event:
  bool allow_close = true;
  try
  {
    mrptEventWindowClosed ev(m_win3D, true /* allow close */);
    m_win3D->publishEvent(ev);
    allow_close = ev.allow_close;
  }
  catch (...)
  {
  }
  if (!allow_close && event.CanVeto())
  {
    return;  // Don't process this close event.
  }

  //	cout << "[C3DWindowDialog::OnClose]" << "\n";
  // The user object may be gone before wx deletes this window, so forget it now:
  auto* win3D = m_win3D;
  forgetUserWindow();

  // Set the m_hwnd=nullptr in our parent object, and signal we are destroyed:
  win3D->notifyChildWindowDestruction();

  event.Skip();  // keep processing by parent classes.
}

// Menu: Close
void C3DWindowDialog::OnMenuClose(wxCommandEvent&) { Close(); }
// Menu: About
void C3DWindowDialog::OnMenuAbout(wxCommandEvent&)
{
  ::wxMessageBox(
      _("3D Scene viewer\n Class gui::CDisplayWindow3D\n MRPT C++ library"), _("About..."));
}

void C3DWindowDialog::OnChar(wxKeyEvent& ev)
{
#if MRPT_HAS_OPENGL
  CMyGLCanvas_DisplayWindow3D::display3D_processKeyEvent(m_win3D, ev);
#endif
}

void C3DWindowDialog::OnResize(wxSizeEvent& event)
{
#if MRPT_HAS_OPENGL
  // Send the event:
  if (m_win3D)
  {
    try
    {
      m_win3D->publishEvent(
          mrptEventWindowResize(m_win3D, event.GetSize().GetWidth(), event.GetSize().GetHeight()));
    }
    catch (...)
    {
    }
  }
  event.Skip();  // so it's processed by the wx system!
#endif
}

#endif  // MRPT_HAS_WXWIDGETS

/*---------------------------------------------------------------
          Constructor
 ---------------------------------------------------------------*/
CDisplayWindow3D::CDisplayWindow3D(
    const std::string& windowCaption,
    unsigned int initialWindowWidth,
    unsigned int initialWindowHeight) :
    CBaseGUIWindow(static_cast<void*>(this), 300, 399, windowCaption),
    m_lastFullScreen(mrpt::Clock::now())
{
  m_3Dscene = Scene::Create();
  CBaseGUIWindow::createWxWindow(initialWindowWidth, initialWindowHeight);
}

CDisplayWindow3D::Ptr CDisplayWindow3D::Create(
    const std::string& windowCaption,
    unsigned int initialWindowWidth,
    unsigned int initialWindowHeight)
{
  return std::make_shared<CDisplayWindow3D>(windowCaption, initialWindowWidth, initialWindowHeight);
}
/*---------------------------------------------------------------
          Destructor
 ---------------------------------------------------------------*/
CDisplayWindow3D::~CDisplayWindow3D()
{
  // get lock so we make sure nobody else is touching the window right now.
  bool lock_ok = m_csAccess3DScene.try_lock_for(std::chrono::seconds(2));
  if (lock_ok) m_csAccess3DScene.unlock();

  CBaseGUIWindow::destroyWxWindow();

  if (!lock_ok) std::cerr << "[~CDisplayWindow3D] Warning: Timeout acquiring mutex lock.\n";
}

/*---------------------------------------------------------------
          resize
 ---------------------------------------------------------------*/
void CDisplayWindow3D::resize(
    [[maybe_unused]] unsigned int width, [[maybe_unused]] unsigned int height)
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  if (!isOpen())
  {
    cerr << "[CDisplayWindow3D::setPos] Window closed!: " << m_caption << "\n";
    return;
  }

  // Send a request to destroy this object:
  auto REQ = std::make_unique<WxSubsystem::TRequestToWxMainThread>();
  REQ->source3D = this;
  REQ->OPCODE = WxSubsystem::OpCode::WIN3D_SET_SIZE;
  REQ->x = width;
  REQ->y = height;
  WxSubsystem::PushPendingWxRequest(std::move(REQ));
#endif
}

/*---------------------------------------------------------------
          setPos
 ---------------------------------------------------------------*/
void CDisplayWindow3D::setPos([[maybe_unused]] int x, [[maybe_unused]] int y)
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  if (!isOpen())
  {
    cerr << "[CDisplayWindow3D::setPos] Window closed!: " << m_caption << "\n";
    return;
  }

  // Send a request to destroy this object:
  auto REQ = std::make_unique<WxSubsystem::TRequestToWxMainThread>();
  REQ->source3D = this;
  REQ->OPCODE = WxSubsystem::OpCode::WIN3D_SET_POS;
  REQ->x = x;
  REQ->y = y;
  WxSubsystem::PushPendingWxRequest(std::move(REQ));
#endif
}

/*---------------------------------------------------------------
          setWindowTitle
 ---------------------------------------------------------------*/
void CDisplayWindow3D::setWindowTitle([[maybe_unused]] const std::string& str)
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  if (!isOpen())
  {
    cerr << "[CDisplayWindow3D::setWindowTitle] Window closed!: " << m_caption << "\n";
    return;
  }

  // Send a request to destroy this object:
  auto REQ = std::make_unique<WxSubsystem::TRequestToWxMainThread>();
  REQ->source3D = this;
  REQ->OPCODE = WxSubsystem::OpCode::WIN3D_SET_TITLE;
  REQ->str = str;
  WxSubsystem::PushPendingWxRequest(std::move(REQ));
#endif
}

viz::Scene::Ptr& CDisplayWindow3D::get3DSceneAndLock()
{
  m_csAccess3DScene.lock();
  return m_3Dscene;
}

void CDisplayWindow3D::unlockAccess3DScene() { m_csAccess3DScene.unlock(); }

void CDisplayWindow3D::forceRepaint()
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  if (isOpen())
  {
    // Send refresh request:
    auto REQ = std::make_unique<WxSubsystem::TRequestToWxMainThread>();
    REQ->source3D = this;
    REQ->OPCODE = WxSubsystem::OpCode::WIN3D_FORCE_REPAINT;
    WxSubsystem::PushPendingWxRequest(std::move(REQ));
  }
#endif
}

/*---------------------------------------------------------------
          setCameraElevationDeg
 ---------------------------------------------------------------*/
void CDisplayWindow3D::setCameraElevationDeg([[maybe_unused]] float deg)
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  auto lck = mrpt::lockHelper(m_mtx);
  auto* win = static_cast<C3DWindowDialog*>(m_hwnd.get());
  if (win != nullptr)
  {
    win->m_canvas->orbitCameraController().setElevationDegrees(deg);
  }
#endif
}

void CDisplayWindow3D::useCameraFromScene([[maybe_unused]] bool useIt)
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  auto lck = mrpt::lockHelper(m_mtx);
  auto* win = static_cast<C3DWindowDialog*>(m_hwnd.get());
  if (win != nullptr)
  {
    win->m_canvas->setUseCameraFromScene(useIt);
  }
#endif
}

/*---------------------------------------------------------------
          setCameraAzimuthDeg
 ---------------------------------------------------------------*/
void CDisplayWindow3D::setCameraAzimuthDeg([[maybe_unused]] float deg)
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  auto lck = mrpt::lockHelper(m_mtx);
  auto* win = static_cast<C3DWindowDialog*>(m_hwnd.get());
  if (win != nullptr)
  {
    win->m_canvas->orbitCameraController().setAzimuthDegrees(deg);
  }
#endif
}

/*---------------------------------------------------------------
          setCameraPointingToPoint
 ---------------------------------------------------------------*/
void CDisplayWindow3D::setCameraPointingToPoint(
    [[maybe_unused]] float x, [[maybe_unused]] float y, [[maybe_unused]] float z)
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  auto lck = mrpt::lockHelper(m_mtx);
  auto* win = static_cast<C3DWindowDialog*>(m_hwnd.get());
  if (win != nullptr)
  {
    win->m_canvas->orbitCameraController().setCameraPointing(x, y, z);
  }
#endif
}

/*---------------------------------------------------------------
          setCameraZoom
 ---------------------------------------------------------------*/
void CDisplayWindow3D::setCameraZoom([[maybe_unused]] float zoom)
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  auto lck = mrpt::lockHelper(m_mtx);
  auto* win = static_cast<C3DWindowDialog*>(m_hwnd.get());
  if (win != nullptr)
  {
    win->m_canvas->orbitCameraController().setZoomDistance(zoom);
  }
#endif
}

/*---------------------------------------------------------------
          setProjectiveModel
 ---------------------------------------------------------------*/
void CDisplayWindow3D::setProjectiveModel([[maybe_unused]] bool isProjective)
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  auto lck = mrpt::lockHelper(m_mtx);
  auto* win = static_cast<C3DWindowDialog*>(m_hwnd.get());
  if (win != nullptr)
  {
    win->m_canvas->orbitCameraController().setProjectiveModel(isProjective);
  }
#endif
}

void CDisplayWindow3D::setMinRange(float new_min)
{
  std::lock_guard<std::recursive_timed_mutex> lck(m_csAccess3DScene);
  if (m_3Dscene)
  {
    mrpt::viz::Viewport::Ptr gl_view = m_3Dscene->getViewport("main");
    if (gl_view)
    {
      float m = 0;
      float M = 0;
      gl_view->getViewportClipDistances(m, M);
      gl_view->setViewportClipDistances(new_min, M);
    }
  }
}
void CDisplayWindow3D::setMaxRange(float new_max)
{
  std::lock_guard<std::recursive_timed_mutex> lck(m_csAccess3DScene);
  if (m_3Dscene)
  {
    mrpt::viz::Viewport::Ptr gl_view = m_3Dscene->getViewport("main");
    if (gl_view)
    {
      float m = 0;
      float M = 0;
      gl_view->getViewportClipDistances(m, M);
      gl_view->setViewportClipDistances(m, new_max);
    }
  }
}

float CDisplayWindow3D::getFOV() const
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  auto lck = mrpt::lockHelper(m_mtx);
  const auto* win = static_cast<const C3DWindowDialog*>(m_hwnd.get());
  if (win != nullptr)
  {
    return win->m_canvas->orbitCameraController().getFOVdeg();
  }
#endif
  return .0f;
}

void CDisplayWindow3D::setFOV(float v)
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  auto lck = mrpt::lockHelper(m_mtx);
  const auto* win = static_cast<const C3DWindowDialog*>(m_hwnd.get());
  if (win != nullptr)
  {
    win->m_canvas->orbitCameraController().setFOVdeg(v);
  }
#else
  (void)v;
#endif
}

/*---------------------------------------------------------------
          getCameraElevationDeg
 ---------------------------------------------------------------*/
float CDisplayWindow3D::getCameraElevationDeg() const
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  auto lck = mrpt::lockHelper(m_mtx);
  const auto* win = static_cast<const C3DWindowDialog*>(m_hwnd.get());
  return win != nullptr ? win->m_canvas->orbitCameraController().getElevationDegrees() : 0;
#else
  return 0;
#endif
}

/*---------------------------------------------------------------
          getCameraAzimuthDeg
 ---------------------------------------------------------------*/
float CDisplayWindow3D::getCameraAzimuthDeg() const
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  auto lck = mrpt::lockHelper(m_mtx);
  const auto* win = static_cast<const C3DWindowDialog*>(m_hwnd.get());
  return win != nullptr ? win->m_canvas->orbitCameraController().getAzimuthDegrees() : 0;
#else
  return 0;
#endif
}

/*---------------------------------------------------------------
          getCameraPointingToPoint
 ---------------------------------------------------------------*/
void CDisplayWindow3D::getCameraPointingToPoint(
    [[maybe_unused]] float& x, [[maybe_unused]] float& y, [[maybe_unused]] float& z) const
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  auto lck = mrpt::lockHelper(m_mtx);
  const auto* win = static_cast<const C3DWindowDialog*>(m_hwnd.get());
  if (win != nullptr)
  {
    x = win->m_canvas->orbitCameraController().getCameraPointingX();
    y = win->m_canvas->orbitCameraController().getCameraPointingY();
    z = win->m_canvas->orbitCameraController().getCameraPointingZ();
  }
  else
  {
    x = y = z = 0;
  }
#endif
}

/*---------------------------------------------------------------
          getCameraZoom
 ---------------------------------------------------------------*/
float CDisplayWindow3D::getCameraZoom() const
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  auto lck = mrpt::lockHelper(m_mtx);
  const auto* win = static_cast<const C3DWindowDialog*>(m_hwnd.get());
  return win != nullptr ? win->m_canvas->orbitCameraController().getZoomDistance() : 0;
#else
  return 0;
#endif
}

/*---------------------------------------------------------------
          isCameraProjective
 ---------------------------------------------------------------*/
bool CDisplayWindow3D::isCameraProjective() const
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  auto lck = mrpt::lockHelper(m_mtx);
  const auto* win = static_cast<const C3DWindowDialog*>(m_hwnd.get());
  return win != nullptr ? win->m_canvas->orbitCameraController().isProjectiveModel() : true;
#else
  return true;
#endif
}

/*---------------------------------------------------------------
          getLastMousePosition
 ---------------------------------------------------------------*/
std::optional<mrpt::img::TPixelCoord> CDisplayWindow3D::getLastMousePosition() const
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  auto lck = mrpt::lockHelper(m_mtx);
  const auto* win = static_cast<const C3DWindowDialog*>(m_hwnd.get());
  if (win == nullptr)
  {
    return std::nullopt;
  }
  int x = 0;
  int y = 0;
  win->m_canvas->getLastMousePosition(x, y);
  return mrpt::img::TPixelCoord(x, y);
#else
  return std::nullopt;
#endif
}

/*---------------------------------------------------------------
          getLastMousePositionRay
 ---------------------------------------------------------------*/
std::optional<mrpt::math::TLine3D> CDisplayWindow3D::getLastMousePositionRay() const
{
  const auto mousePos = getLastMousePosition();
  if (!mousePos)
  {
    return std::nullopt;
  }

  std::lock_guard<std::recursive_timed_mutex> lck(m_csAccess3DScene);

  return m_3Dscene->getViewport("main")->get3DRayForPixelCoord(*mousePos);
}

/*---------------------------------------------------------------
          setCursorCross
 ---------------------------------------------------------------*/
void CDisplayWindow3D::setCursorCross([[maybe_unused]] bool cursorIsCross)
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  if (!isOpen())
  {
    return;
  }

  // wx windows can only be modified from the wx thread:
  auto REQ = std::make_unique<WxSubsystem::TRequestToWxMainThread>();
  REQ->source3D = this;
  REQ->OPCODE = WxSubsystem::OpCode::RUN_USER_FUNCTION;
  REQ->userFunction = [this, cursorIsCross]()
  {
    if (auto* win = static_cast<C3DWindowDialog*>(getWxObject()); win != nullptr)
    {
      win->m_canvas->SetCursor(*(cursorIsCross ? wxCROSS_CURSOR : wxSTANDARD_CURSOR));
    }
  };
  WxSubsystem::PushPendingWxRequest(std::move(REQ));
#endif
}

/*---------------------------------------------------------------
          grabImagesStart
 ---------------------------------------------------------------*/
void CDisplayWindow3D::grabImagesStart(const std::string& grab_imgs_prefix)
{
  m_grab_imgs_prefix = grab_imgs_prefix;
  m_grab_imgs_idx = 0;
}

/*---------------------------------------------------------------
          grabImagesStop
 ---------------------------------------------------------------*/
void CDisplayWindow3D::grabImagesStop() { m_grab_imgs_prefix.clear(); }
/*---------------------------------------------------------------
          grabImageGetNextFile
 ---------------------------------------------------------------*/
std::string CDisplayWindow3D::grabImageGetNextFile()
{
  if (m_grab_imgs_prefix.empty())
  {
    return {};
  }

  return mrpt::format("%s%06u.png", m_grab_imgs_prefix.c_str(), m_grab_imgs_idx++);
}

/*---------------------------------------------------------------
          captureImagesStart
 ---------------------------------------------------------------*/
void CDisplayWindow3D::captureImagesStart() { m_is_capturing_imgs = true; }
/*---------------------------------------------------------------
          captureImagesStop
 ---------------------------------------------------------------*/
void CDisplayWindow3D::captureImagesStop() { m_is_capturing_imgs = false; }
/*---------------------------------------------------------------
          getLastWindowImage
 ---------------------------------------------------------------*/
bool CDisplayWindow3D::getLastWindowImage(mrpt::img::CImage& out_img) const
{
  bool ret = false;

  {
    std::lock_guard<std::mutex> lock(m_last_captured_img_cs);
    if (m_last_captured_img)
    {
      out_img = *m_last_captured_img;  // Copy the full image
      ret = true;
    }
  }
  return ret;
}

/*---------------------------------------------------------------
          getLastWindowImagePtr
 ---------------------------------------------------------------*/
CImage::ConstPtr CDisplayWindow3D::getLastWindowImagePtr() const
{
  std::lock_guard<std::mutex> lock(m_last_captured_img_cs);
  return m_last_captured_img;
}

void CDisplayWindow3D::internal_setRenderingFPS(double FPS)
{
  auto lck = mrpt::lockHelper(m_last_FPS_mtx);

  const double ALPHA = 0.95;
  m_last_FPS = ALPHA * m_last_FPS + (1 - ALPHA) * FPS;
}

double CDisplayWindow3D::getRenderingFPS() const
{
  auto lck = mrpt::lockHelper(m_last_FPS_mtx);
  return m_last_FPS;
}

// Called by CMyGLCanvas_DisplayWindow3D::OnPostRenderSwapBuffers
void CDisplayWindow3D::internal_emitGrabImageEvent(const std::string& fil)
{
  const mrptEvent3DWindowGrabImageFile ev(this, fil);
  publishEvent(ev);
}

// Returns the "main" viewport of the scene.
mrpt::viz::Viewport::Ptr CDisplayWindow3D::getDefaultViewport()
{
  std::lock_guard<std::recursive_timed_mutex> lck(m_csAccess3DScene);
  return m_3Dscene->getViewport("main");
}

void CDisplayWindow3D::setImageView(const mrpt::img::CImage& img)
{
  std::lock_guard<std::recursive_timed_mutex> lck(m_csAccess3DScene);
  m_3Dscene->getViewport("main")->setImageView(img);
}

void CDisplayWindow3D::setImageView(mrpt::img::CImage&& img)
{
  std::lock_guard<std::recursive_timed_mutex> lck(m_csAccess3DScene);
  m_3Dscene->getViewport("main")->setImageView(std::move(img));
}

CDisplayWindow3DLocker::CDisplayWindow3DLocker(
    CDisplayWindow3D& win, mrpt::viz::Scene::Ptr& out_scene_ptr) :
    m_win(win)
{
  out_scene_ptr = m_win.get3DSceneAndLock();
}
CDisplayWindow3DLocker::CDisplayWindow3DLocker(CDisplayWindow3D& win) : m_win(win)
{
  m_win.get3DSceneAndLock();
}
CDisplayWindow3DLocker::~CDisplayWindow3DLocker() { m_win.unlockAccess3DScene(); }

void CDisplayWindow3D::sendFunctionToRunOnGUIThread(const std::function<void(void)>& f)
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  if (!isOpen())
  {
    return;
  }

  auto REQ = std::make_unique<WxSubsystem::TRequestToWxMainThread>();
  REQ->source3D = this;
  REQ->OPCODE = WxSubsystem::OpCode::RUN_USER_FUNCTION;
  REQ->userFunction = f;
  WxSubsystem::PushPendingWxRequest(std::move(REQ));

#else
  (void)f;
#endif
}

void CDisplayWindow3D::sendFunctionWithShaderManager(
    const std::function<void(mrpt::opengl::ShaderProgramManager&)>& f)
{
  // Wrap the caller's callback: when executed on the GUI thread, retrieve
  // the ShaderProgramManager from the canvas's CompiledScene and call f.
  sendFunctionToRunOnGUIThread(
      [this, f]()
      {
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
        auto* win = static_cast<C3DWindowDialog*>(m_hwnd.get());
        if (!win || !win->m_canvas)
        {
          return;
        }
        auto* mgr = win->m_canvas->getShaderManager();
        if (mgr) f(*mgr);
#else
        (void)this;
        (void)f;
#endif
      });
}

bool CDisplayWindow3D::is_GL_context_created() const
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  auto lck = mrpt::lockHelper(m_mtx);
  const auto* win = static_cast<const C3DWindowDialog*>(m_hwnd.get());
  if (win == nullptr || win->m_canvas == nullptr)
  {
    return false;
  }
  return win->m_canvas->is_GL_context_created();
#else
  THROW_EXCEPTION("This function requires wxWidgets and OpenGL");
#endif
}

bool CDisplayWindow3D::wait_for_GL_context(const double timeout_seconds) const
{
  const double t0 = mrpt::Clock::nowDouble();
  bool ok = false;
  while (!(ok = is_GL_context_created()) && mrpt::Clock::nowDouble() - t0 < timeout_seconds)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return ok;
}
