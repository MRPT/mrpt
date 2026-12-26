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
#include <mrpt/core/round.h>
#include <mrpt/gui/CDisplayWindow.h>
#include <mrpt/gui/WxSubsystem.h>
#include <mrpt/gui/WxUtils.h>
#include <mrpt/gui/config.h>  // MRPT_HAS_WXWIDGETS
#include <mrpt/img/CImage.h>
#include <mrpt/opengl/config.h>  // MRPT_HAS_OPENGL
#include <mrpt/system/os.h>

using namespace mrpt;
using namespace mrpt::math;
using namespace mrpt::gui;
using namespace mrpt::system;
using namespace std;
using namespace mrpt::img;

#if MRPT_HAS_WXWIDGETS

BEGIN_EVENT_TABLE(CWindowDialog, wxFrame)

END_EVENT_TABLE()

const wxWindowID CWindowDialog::ID_IMAGE_BITMAP = wxNewId();
const wxWindowID ID_MENUITEM1 = wxNewId();
const wxWindowID ID_MENUITEM2 = wxNewId();
const wxWindowID ID_MENUITEM3 = wxNewId();

CWindowDialog::wxMRPTImageControl::wxMRPTImageControl(
    wxWindow* parent, wxWindowID winID, int x, int y, int width, int height) :
    m_img(nullptr)
{
  this->Create(parent, winID, wxPoint(x, y), wxSize(width, height));

  Bind(wxEVT_PAINT, &CWindowDialog::wxMRPTImageControl::OnPaint, this);
  Bind(wxEVT_LEFT_DOWN, &CWindowDialog::wxMRPTImageControl::OnMouseClick, this);
  Bind(wxEVT_CHAR, &CWindowDialog::wxMRPTImageControl::OnChar, this, wxID_ANY);
  Bind(wxEVT_CHAR, &CWindowDialog::wxMRPTImageControl::OnChar, this);
}

CWindowDialog::wxMRPTImageControl::~wxMRPTImageControl()
{
  std::lock_guard<std::mutex> lock(m_img_cs);
  if (m_img) m_img.reset();
}

void CWindowDialog::wxMRPTImageControl::OnMouseClick(wxMouseEvent& ev)
{
  // std::lock_guard<std::mutex>	lock( m_mouse_cs);
  m_last_mouse_click = ev.GetPosition();
}

void CWindowDialog::wxMRPTImageControl::OnChar([[maybe_unused]] wxKeyEvent& ev) {}
void CWindowDialog::wxMRPTImageControl::AssignImage(wxBitmap* img)
{
  std::lock_guard<std::mutex> lock(m_img_cs);
  m_img.reset(img);
}

void CWindowDialog::wxMRPTImageControl::OnPaint([[maybe_unused]] wxPaintEvent& ev)
{
  wxPaintDC dc(this);

  std::lock_guard<std::mutex> lock(m_img_cs);
  if (!m_img)
  {
    // Erase background:
    return;
  }

  dc.DrawBitmap(*m_img, 0, 0);
}

void CWindowDialog::wxMRPTImageControl::GetBitmap(wxBitmap& bmp)
{
  std::lock_guard<std::mutex> lock(m_img_cs);
  if (!m_img)
  {
    return;
  }
  bmp = *m_img;
}

CWindowDialog::CWindowDialog(
    CDisplayWindow* win2D,
    WxSubsystem::CWXMainFrame* parent,
    wxWindowID id,
    const std::string& caption,
    wxSize initialSize) :
    m_win2D(win2D), m_mainFrame(parent)
{
  Create(
      parent, id, caption.c_str(), wxDefaultPosition, initialSize, wxDEFAULT_FRAME_STYLE, _T("id"));
  SetClientSize(initialSize);

  wxIcon FrameIcon;
  FrameIcon.CopyFromBitmap(mrpt::gui::WxSubsystem::GetMRPTDefaultIcon());
  SetIcon(FrameIcon);

  // Create the image object:
  m_image = new CWindowDialog::wxMRPTImageControl(this, ID_IMAGE_BITMAP, 0, 0, 10, 10);

  // wxCLIP_CHILDREN seems to avoid flicker
  SetWindowStyle(GetWindowStyle() | wxCLIP_CHILDREN);

  // Menu:
  auto* MenuBar1 = new wxMenuBar();

  auto* Menu1 = new wxMenu();
  wxMenuItem* MenuItem3 =
      new wxMenuItem(Menu1, ID_MENUITEM3, _("Save to file..."), _(""), wxITEM_NORMAL);
  Menu1->Append(MenuItem3);
  wxMenuItem* MenuItem1 = new wxMenuItem(Menu1, ID_MENUITEM1, _("Close"), _(""), wxITEM_NORMAL);
  Menu1->Append(MenuItem1);
  MenuBar1->Append(Menu1, _("&File"));

  auto* Menu2 = new wxMenu();
  wxMenuItem* MenuItem2 = new wxMenuItem(Menu2, ID_MENUITEM2, _("About..."), _(""), wxITEM_NORMAL);
  Menu2->Append(MenuItem2);
  MenuBar1->Append(Menu2, _("&Help"));

  SetMenuBar(MenuBar1);

  // Events:
  Bind(wxEVT_CLOSE_WINDOW, &CWindowDialog::OnClose, this, wxID_ANY);
  Bind(wxEVT_MENU, &CWindowDialog::OnMenuClose, this, ID_MENUITEM1);
  Bind(wxEVT_MENU, &CWindowDialog::OnMenuAbout, this, ID_MENUITEM2);
  Bind(wxEVT_MENU, &CWindowDialog::OnMenuSave, this, ID_MENUITEM3);

  Bind(wxEVT_KEY_DOWN, &CWindowDialog::OnChar, this, wxID_ANY);
  Bind(wxEVT_CHAR, &CWindowDialog::OnChar, this, wxID_ANY);

  m_image->Bind(wxEVT_KEY_DOWN, &CWindowDialog::OnChar, this);
  m_image->Bind(wxEVT_SIZE, &CWindowDialog::OnResize, this);

  m_image->Bind(wxEVT_LEFT_DOWN, &CWindowDialog::OnMouseDown, this);
  m_image->Bind(wxEVT_RIGHT_DOWN, &CWindowDialog::OnMouseDown, this);
  m_image->Bind(wxEVT_MOTION, &CWindowDialog::OnMouseMove, this);

  // Increment number of windows:
  // int winCount =
  WxSubsystem::CWXMainFrame::notifyWindowCreation();

  // this->Iconize(false);
}

// Destructor
CWindowDialog::~CWindowDialog() = default;

void CWindowDialog::forgetUserWindow()
{
  if (m_win2D == nullptr)
  {
    return;  // Already done
  }
  m_win2D = nullptr;

  // Decrement number of windows:
  WxSubsystem::CWXMainFrame::notifyWindowDestruction();
}

// OnClose event:
void CWindowDialog::OnClose(wxCloseEvent& event)
{
  if (!m_win2D)
  {
    event.Skip();
    return;  // Already closed, waiting for wx to delete it.
  }

  // Send the event:
  bool allow_close = true;
  try
  {
    mrptEventWindowClosed ev(m_win2D, true /* allow close */);
    m_win2D->publishEvent(ev);
    allow_close = ev.allow_close;
  }
  catch (...)
  {
  }
  if (!allow_close && event.CanVeto())
  {
    return;  // Don't process this close event.
  }

  // The user object may be gone before wx deletes this window, so forget it now:
  auto* win2D = m_win2D;
  forgetUserWindow();

  // Set the m_hwnd=nullptr in our parent object, and signal we are destroyed:
  win2D->notifyChildWindowDestruction();

  event.Skip();  // keep processing by parent classes.
}

void CWindowDialog::OnKeyDown(wxKeyEvent& event)
{
  event.Skip();  // So OnChar event is produced.
}

void CWindowDialog::OnChar(wxKeyEvent& event)
{
  if (m_win2D)
  {
    const int code = event.GetKeyCode();
    const mrptKeyModifier mod = mrpt::gui::keyEventToMrptKeyModifier(event);

    {
      auto lck = mrpt::lockHelper(m_win2D->m_mtx);
      m_win2D->m_keyPushedCode = code;
      m_win2D->m_keyPushedModifier = mod;
      m_win2D->m_keyPushed = true;
    }

    // Send the event:
    try
    {
      m_win2D->publishEvent(mrptEventWindowChar(m_win2D, code, mod));
    }
    catch (...)
    {
    }
  }
  event.Skip();
}

void CWindowDialog::OnResize(wxSizeEvent& event)
{
  // Send the event:
  if (m_win2D && m_win2D->hasSubscribers())
  {
    try
    {
      m_win2D->publishEvent(
          mrptEventWindowResize(m_win2D, event.GetSize().GetWidth(), event.GetSize().GetHeight()));
    }
    catch (...)
    {
    }
  }
  event.Skip();  // so it's processed by the wx system!
}

void CWindowDialog::OnMouseDown(wxMouseEvent& event)
{
  // Send the event:
  if (m_win2D && m_win2D->hasSubscribers())
  {
    try
    {
      m_win2D->publishEvent(mrptEventMouseDown(
          m_win2D, TPixelCoord(event.GetX(), event.GetY()), event.LeftDown(), event.RightDown()));
    }
    catch (...)
    {
    }
  }
  event.Skip();  // so it's processed by the wx system!
}

void CWindowDialog::OnMouseMove(wxMouseEvent& event)
{
  if (m_win2D)
  {
    auto lck = mrpt::lockHelper(m_win2D->m_mtx);
    m_image->m_last_mouse_point = event.GetPosition();
  }

  // Send the event:
  if (m_win2D && m_win2D->hasSubscribers())
  {
    try
    {
      m_win2D->publishEvent(mrptEventMouseMove(
          m_win2D, TPixelCoord(event.GetX(), event.GetY()), event.LeftDown(), event.RightDown()));
    }
    catch (...)
    {
    }
  }
  event.Skip();  // so it's processed by the wx system!
}

// Menu: Close
void CWindowDialog::OnMenuClose([[maybe_unused]] wxCommandEvent& event) { Close(); }
// Menu: About
void CWindowDialog::OnMenuAbout([[maybe_unused]] wxCommandEvent& event)
{
  ::wxMessageBox(_("Image viewer\n Class gui::CDisplayWindow\n MRPT C++ library"), _("About..."));
}

// Menu: Save to file
void CWindowDialog::OnMenuSave([[maybe_unused]] wxCommandEvent& event)
{
  wxFileDialog dialog(
      this, wxT("Save image as..."), wxT("."), wxT("image.png"),
      wxT("PNG image files (*.png)|*.png"), wxFD_SAVE | wxFD_OVERWRITE_PROMPT);

  if (wxID_OK == dialog.ShowModal())
  {
    try
    {
      wxBitmap bmp;
      m_image->GetBitmap(bmp);
      bmp.SaveFile(dialog.GetPath(), wxBITMAP_TYPE_PNG);
    }
    catch (...)
    {
    }
  }
}

#endif

CDisplayWindow::Ptr CDisplayWindow::Create(
    const std::string& windowCaption, unsigned int initWidth, unsigned int initHeight)
{
  return std::make_shared<CDisplayWindow>(windowCaption, initWidth, initHeight);
}
/*---------------------------------------------------------------
          Constructor
 ---------------------------------------------------------------*/
CDisplayWindow::CDisplayWindow(
    const std::string& windowCaption, unsigned int initWidth, unsigned int initHeight) :
    CBaseGUIWindow(static_cast<void*>(this), 200, 299, windowCaption)

{
  CBaseGUIWindow::createWxWindow(initWidth, initHeight);
}

/*---------------------------------------------------------------
          Destructor
 ---------------------------------------------------------------*/
CDisplayWindow::~CDisplayWindow() { CBaseGUIWindow::destroyWxWindow(); }
/** Set cursor style to default (cursorIsCross=false) or to a cross
 * (cursorIsCross=true) */
void CDisplayWindow::setCursorCross([[maybe_unused]] bool cursorIsCross)
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  if (!isOpen())
  {
    return;
  }

  // wx windows can only be modified from the wx thread:
  auto REQ = std::make_unique<WxSubsystem::TRequestToWxMainThread>();
  REQ->source2D = this;
  REQ->OPCODE = WxSubsystem::OpCode::RUN_USER_FUNCTION;
  REQ->userFunction = [this, cursorIsCross]()
  {
    if (auto* win = static_cast<CWindowDialog*>(getWxObject()); win != nullptr)
    {
      win->m_image->SetCursor(*(cursorIsCross ? wxCROSS_CURSOR : wxSTANDARD_CURSOR));
    }
  };
  WxSubsystem::PushPendingWxRequest(std::move(REQ));
#endif
}

/*---------------------------------------------------------------
          getLastMousePosition
 ---------------------------------------------------------------*/
std::optional<mrpt::img::TPixelCoord> CDisplayWindow::getLastMousePosition() const
{
#if MRPT_HAS_WXWIDGETS && MRPT_HAS_OPENGL
  auto lck = mrpt::lockHelper(m_mtx);
  const auto* win = static_cast<const CWindowDialog*>(m_hwnd.get());
  if (!win)
  {
    return std::nullopt;
  }
  int x = win->m_image->m_last_mouse_point.x;
  int y = win->m_image->m_last_mouse_point.y;
  return mrpt::img::TPixelCoord(x, y);
#else
  return std::nullopt;
#endif
}

/*---------------------------------------------------------------
          showImage
 ---------------------------------------------------------------*/
void CDisplayWindow::showImage([[maybe_unused]] const CImage& img)
{
#if MRPT_HAS_WXWIDGETS
  MRPT_START
  if (!isOpen())
  {
    return;
  }

  // Send message of new image:
  auto REQ = std::make_unique<WxSubsystem::TRequestToWxMainThread>();
  REQ->source2D = this;
  REQ->OPCODE = WxSubsystem::OpCode::WIN2D_UPDATE_IMAGE;
  REQ->image.reset(mrpt::gui::MRPTImage2wxImage(img));
  WxSubsystem::PushPendingWxRequest(std::move(REQ));

  MRPT_END
#endif
}

/*---------------------------------------------------------------
          plot
 ---------------------------------------------------------------*/
void CDisplayWindow::plot(const CVectorFloat& x, const CVectorFloat& y)
{
  MRPT_START

  ASSERT_(x.size() == y.size());

  const int ox = 40;
  const int oy = 40;

  // Suboptimal but...
  CImage imgColor(640, 480, mrpt::img::CH_RGB);
  // Draw axis:
  imgColor.filledRectangle({0, 0}, {640, 480}, TColor(255, 255, 255));
  imgColor.line({40, 40}, {560, 40}, TColor::black(), 3);
  imgColor.line({40, 40}, {40, 440}, TColor::black(), 3);
  imgColor.line({560, 40}, {555, 45}, TColor::black(), 3);
  imgColor.line({560, 40}, {555, 35}, TColor::black(), 3);
  imgColor.line({40, 440}, {35, 435}, TColor::black(), 3);
  imgColor.line({40, 440}, {45, 435}, TColor::black(), 3);

  // imgColor.textOut( 550, 25, "x", TColor::black );
  // imgColor.textOut( 25, 430, "y", TColor::black );

  const auto itymx = std::max_element(y.begin(), y.end());
  const auto itymn = std::min_element(y.begin(), y.end());
  float px = (x[x.size() - 1] - x[0]) / 520;
  float py = (*itymx - *itymn) / 400;

  float tpxA = 0;
  float tpyA = 0;

  for (auto itx = x.begin(), ity = y.begin(); itx != x.end(); ++itx, ++ity)
  {
    float tpx = (*itx - x[0]) / px + ox;
    float tpy = (*ity - *itymn) / py + oy;
    imgColor.drawMark({round(tpx), round(tpy)}, TColor(255, 0, 0), 'x');
    if (itx != x.begin())
    {
      imgColor.line({round(tpxA), round(tpyA)}, {round(tpx), round(tpy)}, TColor(0, 0, 255), 3);
    }
    tpxA = tpx;
    tpyA = tpy;
  }  // end for

  showImage(imgColor);

  MRPT_END
}

/*---------------------------------------------------------------
          plot
 ---------------------------------------------------------------*/
void CDisplayWindow::plot(const CVectorFloat& y)
{
  MRPT_START

  ASSERT_(y.size() >= 0);

  const int ox = 40;
  const int oy = 40;

  // Suboptimal but...
  CImage imgColor(640, 480, mrpt::img::CH_RGB);
  // Draw axis:
  imgColor.filledRectangle({0, 0}, {640, 480}, TColor::white());
  imgColor.line({40, 40}, {560, 40}, TColor::black(), 3);
  imgColor.line({40, 40}, {40, 440}, TColor::black(), 3);
  imgColor.line({560, 40}, {555, 45}, TColor::black(), 3);
  imgColor.line({560, 40}, {555, 35}, TColor::black(), 3);
  imgColor.line({40, 440}, {35, 435}, TColor::black(), 3);
  imgColor.line({40, 440}, {45, 435}, TColor::black(), 3);

  imgColor.textOut({550, 25}, "x", TColor::black());
  imgColor.textOut({25, 430}, "y", TColor::black());

  CVectorFloat::const_iterator ity;
  auto itymx = std::max_element(y.begin(), y.end());
  auto itymn = std::min_element(y.begin(), y.end());
  float px = static_cast<float>(y.size()) / 520.0f;
  float py = (*itymx - *itymn) / 400.0f;
  int tpxA = 0;
  int tpyA = 0;

  unsigned int k = 0;

  for (k = 0, ity = y.begin(); ity != y.end(); ++k, ++ity)
  {
    auto tpx = round(static_cast<float>(k) / px + ox);
    auto tpy = round((*ity - *itymn) / py + oy);
    imgColor.drawMark({tpx, tpy}, TColor::red(), 'x');
    if (k > 0)
    {
      imgColor.line({tpxA, tpyA}, {tpx, tpy}, TColor::blue(), 3);
    }
    tpxA = tpx;
    tpyA = tpy;
  }  // end for

  showImage(imgColor);

  MRPT_END
}

/*---------------------------------------------------------------
          resize
 ---------------------------------------------------------------*/
void CDisplayWindow::resize(
    [[maybe_unused]] unsigned int width, [[maybe_unused]] unsigned int height)
{
#if MRPT_HAS_WXWIDGETS
  if (!isOpen())
  {
    cerr << "[CDisplayWindow::resize] Window closed!: " << m_caption << "\n";
    return;
  }

  // Send a request to destroy this object:
  auto REQ = std::make_unique<WxSubsystem::TRequestToWxMainThread>();
  REQ->source2D = this;
  REQ->OPCODE = WxSubsystem::OpCode::WIN2D_SET_SIZE;
  REQ->x = width;
  REQ->y = height;
  WxSubsystem::PushPendingWxRequest(std::move(REQ));
#endif
}

/*---------------------------------------------------------------
          setPos
 ---------------------------------------------------------------*/
void CDisplayWindow::setPos([[maybe_unused]] int x, [[maybe_unused]] int y)
{
#if MRPT_HAS_WXWIDGETS
  if (!isOpen())
  {
    cerr << "[CDisplayWindow::setPos] Window closed!: " << m_caption << "\n";
    return;
  }

  // Send a request to destroy this object:
  auto REQ = std::make_unique<WxSubsystem::TRequestToWxMainThread>();
  REQ->source2D = this;
  REQ->OPCODE = WxSubsystem::OpCode::WIN2D_SET_POS;
  REQ->x = x;
  REQ->y = y;
  WxSubsystem::PushPendingWxRequest(std::move(REQ));
#endif
}

/*---------------------------------------------------------------
          setWindowTitle
 ---------------------------------------------------------------*/
void CDisplayWindow::setWindowTitle([[maybe_unused]] const std::string& str)
{
#if MRPT_HAS_WXWIDGETS
  if (!isOpen())
  {
    cerr << "[CDisplayWindow::setWindowTitle] Window closed!: " << m_caption << "\n";
    return;
  }

  // Send a request to destroy this object:
  auto REQ = std::make_unique<WxSubsystem::TRequestToWxMainThread>();
  REQ->source2D = this;
  REQ->OPCODE = WxSubsystem::OpCode::WIN2D_SET_TITLE;
  REQ->str = str;
  WxSubsystem::PushPendingWxRequest(std::move(REQ));
#endif
}
