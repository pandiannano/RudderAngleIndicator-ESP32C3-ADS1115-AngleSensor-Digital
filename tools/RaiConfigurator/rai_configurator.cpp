// =============================================================================
//  RAI Configurator  -  Windows GUI for the Digital Rudder Angle Indicator
//
//  Native Win32 application (no runtime / installer needed). Talks to the
//  device over its USB serial console (115200 8N1) and sends exactly the text
//  commands documented in the firmware (HELP). The device's replies are shown
//  in the console pane and parsed back into the input fields, so the fields
//  always show the values actually stored in the device.
//
//  Build (MinGW-w64):  see build.sh
// =============================================================================
#ifndef UNICODE
#define UNICODE
#endif
#ifndef _UNICODE
#define _UNICODE
#endif
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <commctrl.h>
#include <commdlg.h>
#include <setupapi.h>
#include <dbt.h>

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cwchar>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "parse_patterns.h"

#define APP_TITLE   L"RAI Configurator"
#define APP_VERSION L"1.0.0"

// -----------------------------------------------------------------------------
//  Control IDs
// -----------------------------------------------------------------------------
enum : int {
  ID_PORT = 100, ID_REFRESH, ID_CONNECT, ID_TAB,
  ID_LOG, ID_CMD, ID_SEND, ID_CLEARLOG, ID_SAVELOG,
  // rudder
  ID_R_CENTRE = 200, ID_R_MAX, ID_R_MIN,
  ID_R_CENTRE_V, ID_R_MAX_V, ID_R_MIN_V, ID_R_SHORT_V, ID_R_OPEN_V,
  ID_R_SET_CENTRE, ID_R_SET_MAX, ID_R_SET_MIN, ID_R_SET_SHORT, ID_R_SET_OPEN,
  ID_R_READ, ID_R_DEFAULTS,
  // float
  ID_F_SHORT_V = 300, ID_F_OPEN_V, ID_F_SET_SHORT, ID_F_SET_OPEN, ID_F_READ, ID_F_DEFAULTS,
  ID_F_LEVEL_EDIT = 320,   // +0..12
  ID_F_LEVEL_REC  = 340,   // +0..12
  ID_F_LEVEL_SET  = 360,   // +0..12
  // meter
  ID_M_CENTRE = 400, ID_M_SCALE, ID_M_DIR, ID_M_LIMIT,
  ID_M_SET_CENTRE, ID_M_SET_SCALE, ID_M_SET_DIR, ID_M_SET_LIMIT,
  ID_M_SHOW, ID_M_DEFAULTS, ID_M_TRACK, ID_M_TRACK_LIVE, ID_M_TEST, ID_M_SWEEP, ID_M_AUTO,
  ID_M_HOME, ID_M_ZERO,
  // alarms
  ID_A_ON = 500, ID_A_OFF, ID_A_APPLY, ID_A_ENABLE, ID_A_DISABLE, ID_A_TEST, ID_A_SHOW,
  ID_A_RUDDER, ID_A_SET_RUDDER, ID_A_LOWLEVEL, ID_A_SET_LOWLEVEL, ID_A_LIST, ID_A_REFRESH,
  ID_A_ACK,
  // general
  ID_G_STATUS = 600, ID_G_RAW, ID_G_HELP, ID_G_MON_MS, ID_G_MON_ON, ID_G_MON_OFF,
  ID_G_RATIO_ON, ID_G_RATIO_OFF, ID_G_SAVE, ID_G_LOAD, ID_G_DEFAULTS_ALL,
};

enum : UINT {
  WM_APP_LINE = WM_APP + 1,      // lParam = std::string* (one line from the device)
  WM_APP_PORT_LOST,              // reader thread lost the port
};

enum { PAGE_RUDDER, PAGE_FLOAT, PAGE_METER, PAGE_ALARM, PAGE_GENERAL, PAGE_COUNT };
constexpr int PAGE_ALWAYS = -1;
constexpr int LEVELS = 13;
constexpr UINT_PTR TIMER_AFTER_CONNECT = 1;
constexpr int MIN_CLIENT_H = 620;   // fits 1920x1080 at 150 % and 1366x768 at 100 %

// -----------------------------------------------------------------------------
//  Globals
// -----------------------------------------------------------------------------
static HINSTANCE g_inst;
static HWND g_main, g_tab, g_log, g_cmd, g_cmdLbl, g_port, g_connect, g_connStatus;
static HFONT g_font, g_fontBold, g_fontBig, g_fontMono, g_fontSmall;
static int g_dpi = 96;

struct Ctl { HWND h; int page; bool dev; };
static std::vector<Ctl> g_ctls;
static std::vector<HWND> g_floatCtls;  // disabled when the firmware is Option 1
static int g_curPage = 0;

// live panel
static HWND g_lvRudder, g_lvOil, g_lvAlarms, g_lvDetail;
static HWND g_rudLive[3];               // "now: x.xxxx V" next to capture buttons
static HWND g_mTrackMin, g_mTrackMax;
static HWND g_fNow, g_fOptionNote, g_mTrackLbl, g_aState, g_gInfo, g_gRatio, g_gMon;
static HWND g_levelEdit[LEVELS], g_levelLbl[LEVELS];

// state parsed from the device
struct DevState {
  float rudder = NAN, sensorV = NAN, floatV = NAN, vdd = NAN, floatOhm = NAN;
  int level = -1, percent = -1, alarms = -1, option = 0;
  std::wstring hmi, fw;
  float meterLimit = 45;
  std::set<std::string> activeAlarms;
} g_dev;

// -----------------------------------------------------------------------------
//  Small helpers
// -----------------------------------------------------------------------------
static int S(int v) { return MulDiv(v, g_dpi, 96); }

static std::wstring widen(const std::string& s) {
  if (s.empty()) return std::wstring();
  int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), nullptr, 0);
  std::wstring w(n, 0);
  MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), &w[0], n);
  return w;
}

static std::string narrow(const std::wstring& w) {
  if (w.empty()) return std::string();
  int n = WideCharToMultiByte(CP_UTF8, 0, w.data(), (int)w.size(), nullptr, 0, nullptr, nullptr);
  std::string s(n, 0);
  WideCharToMultiByte(CP_UTF8, 0, w.data(), (int)w.size(), &s[0], n, nullptr, nullptr);
  return s;
}

static std::wstring getText(HWND h) {
  int n = GetWindowTextLengthW(h);
  std::wstring s(n, 0);
  if (n) GetWindowTextW(h, &s[0], n + 1);
  return s;
}

static void setText(HWND h, const std::wstring& s) {
  if (getText(h) != s) SetWindowTextW(h, s.c_str());
}

static std::wstring fmt(const wchar_t* f, ...) {
  wchar_t b[512];
  va_list ap;
  va_start(ap, f);
  _vsnwprintf(b, 511, f, ap);
  va_end(ap);
  b[511] = 0;
  return b;
}

static std::string fmtA(const char* f, ...) {
  char b[256];
  va_list ap;
  va_start(ap, f);
  vsnprintf(b, sizeof(b), f, ap);
  va_end(ap);
  return b;
}

static void msgError(const std::wstring& m) { MessageBoxW(g_main, m.c_str(), APP_TITLE, MB_ICONWARNING | MB_OK); }

static bool confirm(const std::wstring& m) {
  return MessageBoxW(g_main, m.c_str(), APP_TITLE, MB_ICONQUESTION | MB_YESNO | MB_DEFBUTTON2) == IDYES;
}

// Read a number from an edit box. Accepts ',' as decimal separator.
static bool readNumber(int id, double lo, double hi, double& out, const wchar_t* what) {
  std::wstring s = getText(GetDlgItem(g_main, id));
  for (auto& c : s) if (c == L',') c = L'.';
  while (!s.empty() && iswspace(s.back())) s.pop_back();
  size_t i = 0;
  while (i < s.size() && iswspace(s[i])) i++;
  s = s.substr(i);
  wchar_t* end = nullptr;
  double v = wcstod(s.c_str(), &end);
  if (s.empty() || !end || *end != 0) {
    msgError(fmt(L"%ls: please enter a number.", what));
    SetFocus(GetDlgItem(g_main, id));
    return false;
  }
  if (v < lo || v > hi) {
    msgError(fmt(L"%ls must be between %g and %g.", what, lo, hi));
    SetFocus(GetDlgItem(g_main, id));
    return false;
  }
  out = v;
  return true;
}

// -----------------------------------------------------------------------------
//  Serial port (overlapped I/O, reader thread)
// -----------------------------------------------------------------------------
static HANDLE g_com = INVALID_HANDLE_VALUE;
static HANDLE g_readerThread = nullptr;
static HANDLE g_stopEvent = nullptr;
static std::wstring g_comName;

static DWORD WINAPI readerProc(LPVOID) {
  OVERLAPPED ov = {};
  ov.hEvent = CreateEventW(nullptr, TRUE, FALSE, nullptr);
  std::string line;
  char buf[512];
  bool lost = false;
  for (;;) {
    ResetEvent(ov.hEvent);
    DWORD got = 0;
    if (!ReadFile(g_com, buf, sizeof(buf), &got, &ov)) {
      if (GetLastError() != ERROR_IO_PENDING) { lost = true; break; }
      HANDLE hs[2] = {ov.hEvent, g_stopEvent};
      DWORD w = WaitForMultipleObjects(2, hs, FALSE, INFINITE);
      if (w != WAIT_OBJECT_0) { CancelIo(g_com); WaitForSingleObject(ov.hEvent, 500); break; }
      if (!GetOverlappedResult(g_com, &ov, &got, FALSE)) { lost = true; break; }
    }
    if (WaitForSingleObject(g_stopEvent, 0) == WAIT_OBJECT_0) break;
    for (DWORD i = 0; i < got; i++) {
      char c = buf[i];
      if (c == '\n' || c == '\r') {
        if (!line.empty()) {
          PostMessageW(g_main, WM_APP_LINE, 0, (LPARAM) new std::string(line));
          line.clear();
        }
      } else if (c == '\t' || (unsigned char)c >= 32) {
        if (line.size() < 1000) line += c;
      }
    }
  }
  CloseHandle(ov.hEvent);
  if (lost) PostMessageW(g_main, WM_APP_PORT_LOST, 0, 0);
  return 0;
}

static bool isConnected() { return g_com != INVALID_HANDLE_VALUE; }

static void closePort() {
  if (!isConnected()) return;
  SetEvent(g_stopEvent);
  if (g_readerThread) {
    WaitForSingleObject(g_readerThread, 2000);
    CloseHandle(g_readerThread);
    g_readerThread = nullptr;
  }
  CloseHandle(g_com);
  g_com = INVALID_HANDLE_VALUE;
}

static bool openPort(const std::wstring& name, std::wstring& err) {
  std::wstring path = L"\\\\.\\" + name;
  HANDLE h = CreateFileW(path.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING,
                         FILE_FLAG_OVERLAPPED, nullptr);
  if (h == INVALID_HANDLE_VALUE) {
    DWORD e = GetLastError();
    if (e == ERROR_ACCESS_DENIED) err = L"The port is in use by another program (close the serial terminal / Arduino IDE).";
    else if (e == ERROR_FILE_NOT_FOUND) err = L"The port does not exist. Is the device plugged in?";
    else err = fmt(L"Cannot open the port (Windows error %lu).", e);
    return false;
  }
  DCB dcb = {};
  dcb.DCBlength = sizeof(dcb);
  GetCommState(h, &dcb);
  dcb.BaudRate = 115200;
  dcb.ByteSize = 8;
  dcb.Parity = NOPARITY;
  dcb.StopBits = ONESTOPBIT;
  dcb.fBinary = TRUE;
  dcb.fParity = FALSE;
  dcb.fOutxCtsFlow = FALSE;
  dcb.fOutxDsrFlow = FALSE;
  dcb.fDsrSensitivity = FALSE;
  dcb.fOutX = FALSE;
  dcb.fInX = FALSE;
  // DTR and RTS both asserted: a normal terminal state that does not reset the ESP32-C3
  dcb.fDtrControl = DTR_CONTROL_ENABLE;
  dcb.fRtsControl = RTS_CONTROL_ENABLE;
  if (!SetCommState(h, &dcb)) {
    CloseHandle(h);
    err = L"Cannot configure the port.";
    return false;
  }
  COMMTIMEOUTS to = {};
  to.ReadIntervalTimeout = MAXDWORD;          // return as soon as any byte is there
  to.ReadTotalTimeoutMultiplier = MAXDWORD;
  to.ReadTotalTimeoutConstant = 200;
  to.WriteTotalTimeoutConstant = 2000;
  SetCommTimeouts(h, &to);
  SetupComm(h, 8192, 4096);
  PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);

  g_com = h;
  ResetEvent(g_stopEvent);
  g_readerThread = CreateThread(nullptr, 0, readerProc, nullptr, 0, nullptr);
  return true;
}

static void appendLog(const std::wstring& s);

static bool sendCmd(const std::string& cmd) {
  if (!isConnected()) {
    msgError(L"Not connected. Select the device's COM port and press Connect.");
    return false;
  }
  std::string data = cmd + "\r\n";
  OVERLAPPED ov = {};
  ov.hEvent = CreateEventW(nullptr, TRUE, FALSE, nullptr);
  DWORD wr = 0;
  bool ok = WriteFile(g_com, data.data(), (DWORD)data.size(), &wr, &ov) != 0;
  if (!ok && GetLastError() == ERROR_IO_PENDING) ok = GetOverlappedResult(g_com, &ov, &wr, TRUE) != 0;
  CloseHandle(ov.hEvent);
  if (!ok || wr != data.size()) {
    appendLog(L"*** Write failed - is the device still connected?");
    return false;
  }
  return true;
}

// -----------------------------------------------------------------------------
//  COM port list (registry + friendly names from SetupAPI)
// -----------------------------------------------------------------------------
struct PortInfo { std::wstring name, friendly; };

static std::vector<PortInfo> enumPorts() {
  std::vector<PortInfo> out;
  std::map<std::wstring, std::wstring> friendly;

  static const GUID GUID_PORTS = {0x4d36e978, 0xe325, 0x11ce, {0xbf, 0xc1, 0x08, 0x00, 0x2b, 0xe1, 0x03, 0x18}};
  HDEVINFO di = SetupDiGetClassDevsW(&GUID_PORTS, nullptr, nullptr, DIGCF_PRESENT);
  if (di != INVALID_HANDLE_VALUE) {
    SP_DEVINFO_DATA dd = {};
    dd.cbSize = sizeof(dd);
    for (DWORD i = 0; SetupDiEnumDeviceInfo(di, i, &dd); i++) {
      wchar_t fn[256] = {};
      if (!SetupDiGetDeviceRegistryPropertyW(di, &dd, SPDRP_FRIENDLYNAME, nullptr, (PBYTE)fn, sizeof(fn) - 2, nullptr))
        continue;
      std::wstring f = fn;
      size_t a = f.rfind(L"(COM");
      size_t b = f.find(L')', a == std::wstring::npos ? 0 : a);
      if (a != std::wstring::npos && b != std::wstring::npos) friendly[f.substr(a + 1, b - a - 1)] = f.substr(0, a);
    }
    SetupDiDestroyDeviceInfoList(di);
  }

  HKEY k;
  if (RegOpenKeyExW(HKEY_LOCAL_MACHINE, L"HARDWARE\\DEVICEMAP\\SERIALCOMM", 0, KEY_READ, &k) == ERROR_SUCCESS) {
    for (DWORD i = 0;; i++) {
      wchar_t vn[256], data[64];
      DWORD vnl = 256, dl = sizeof(data), type;
      if (RegEnumValueW(k, i, vn, &vnl, nullptr, &type, (LPBYTE)data, &dl) != ERROR_SUCCESS) break;
      if (type != REG_SZ) continue;
      data[63] = 0;
      PortInfo p;
      p.name = data;
      auto it = friendly.find(p.name);
      if (it != friendly.end()) p.friendly = it->second;
      out.push_back(p);
    }
    RegCloseKey(k);
  }
  for (auto& f : friendly) {   // ports only known to SetupAPI
    bool found = false;
    for (auto& p : out) if (p.name == f.first) found = true;
    if (!found) out.push_back({f.first, f.second});
  }
  // sort COM2 < COM10
  for (size_t i = 0; i < out.size(); i++)
    for (size_t j = i + 1; j < out.size(); j++) {
      int a = _wtoi(out[i].name.c_str() + 3), b = _wtoi(out[j].name.c_str() + 3);
      if (b < a) std::swap(out[i], out[j]);
    }
  return out;
}

static std::wstring loadLastPort() {
  wchar_t v[64] = {};
  DWORD sz = sizeof(v) - 2;
  RegGetValueW(HKEY_CURRENT_USER, L"Software\\RaiConfigurator", L"LastPort", RRF_RT_REG_SZ, nullptr, v, &sz);
  return v;
}

static void saveLastPort(const std::wstring& p) {
  HKEY k;
  if (RegCreateKeyExW(HKEY_CURRENT_USER, L"Software\\RaiConfigurator", 0, nullptr, 0, KEY_WRITE, nullptr, &k, nullptr) ==
      ERROR_SUCCESS) {
    RegSetValueExW(k, L"LastPort", 0, REG_SZ, (const BYTE*)p.c_str(), (DWORD)((p.size() + 1) * 2));
    RegCloseKey(k);
  }
}

static std::wstring portFromCombo() {
  std::wstring s = getText(g_port);
  size_t sp = s.find(L' ');
  if (sp != std::wstring::npos) s = s.substr(0, sp);
  return s;
}

static void refreshPorts() {
  std::wstring cur = portFromCombo();
  if (cur.empty()) cur = loadLastPort();
  SendMessageW(g_port, CB_RESETCONTENT, 0, 0);
  auto ports = enumPorts();
  int sel = -1, guess = -1;
  for (size_t i = 0; i < ports.size(); i++) {
    std::wstring t = ports[i].name;
    if (!ports[i].friendly.empty()) t += L"  -  " + ports[i].friendly;
    SendMessageW(g_port, CB_ADDSTRING, 0, (LPARAM)t.c_str());
    if (ports[i].name == cur) sel = (int)i;
    std::wstring f = ports[i].friendly;
    for (auto& c : f) c = towupper(c);
    if (guess < 0 && (f.find(L"JTAG") != std::wstring::npos || f.find(L"USB SERIAL DEVICE") != std::wstring::npos ||
                      f.find(L"ESP32") != std::wstring::npos))
      guess = (int)i;
  }
  if (sel < 0) sel = guess;
  if (sel < 0 && !ports.empty()) sel = 0;
  if (sel >= 0) SendMessageW(g_port, CB_SETCURSEL, sel, 0);
  else if (!cur.empty()) SetWindowTextW(g_port, cur.c_str());
}

// -----------------------------------------------------------------------------
//  Log pane
// -----------------------------------------------------------------------------
static void appendLog(const std::wstring& s) {
  int len = GetWindowTextLengthW(g_log);
  if (len > 400000) {   // keep the log bounded
    SendMessageW(g_log, EM_SETSEL, 0, 100000);
    SendMessageW(g_log, EM_REPLACESEL, FALSE, (LPARAM)L"");
    len = GetWindowTextLengthW(g_log);
  }
  std::wstring t = s + L"\r\n";
  SendMessageW(g_log, EM_SETSEL, len, len);
  SendMessageW(g_log, EM_REPLACESEL, FALSE, (LPARAM)t.c_str());
  SendMessageW(g_log, EM_SCROLLCARET, 0, 0);
}

static void saveLog() {
  wchar_t file[MAX_PATH] = L"rai_log.txt";
  OPENFILENAMEW of = {};
  of.lStructSize = sizeof(of);
  of.hwndOwner = g_main;
  of.lpstrFilter = L"Text files (*.txt)\0*.txt\0All files\0*.*\0";
  of.lpstrFile = file;
  of.nMaxFile = MAX_PATH;
  of.lpstrDefExt = L"txt";
  of.Flags = OFN_OVERWRITEPROMPT | OFN_PATHMUSTEXIST;
  if (!GetSaveFileNameW(&of)) return;
  std::string data = narrow(getText(g_log));
  HANDLE f = CreateFileW(file, GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
  if (f == INVALID_HANDLE_VALUE) { msgError(L"Cannot write the file."); return; }
  DWORD w;
  WriteFile(f, data.data(), (DWORD)data.size(), &w, nullptr);
  CloseHandle(f);
}

// -----------------------------------------------------------------------------
//  Live panel / UI state
// -----------------------------------------------------------------------------
static void updateLive() {
  if (std::isnan(g_dev.rudder)) setText(g_lvRudder, L"--");
  else setText(g_lvRudder, fmt(L"%+.1f\x00B0", g_dev.rudder));

  if (g_dev.option == 1) setText(g_lvOil, L"n/a");
  else if (g_dev.level == 0) setText(g_lvOil, L"FAULT");
  else if (g_dev.level > 0) setText(g_lvOil, fmt(L"%d %%  (L%d)", g_dev.percent, g_dev.level));
  else setText(g_lvOil, L"--");

  if (g_dev.alarms < 0) setText(g_lvAlarms, L"--");
  else setText(g_lvAlarms, fmt(L"%d", g_dev.alarms));
  InvalidateRect(g_lvAlarms, nullptr, TRUE);

  std::wstring d;
  d += std::isnan(g_dev.sensorV) ? L"Angle sensor --" : fmt(L"Angle sensor %.4f V", g_dev.sensorV);
  if (g_dev.option != 1) d += std::isnan(g_dev.floatV) ? L"   |   Float --" : fmt(L"   |   Float %.4f V", g_dev.floatV);
  d += std::isnan(g_dev.vdd) ? L"   |   VDD --" : fmt(L"   |   VDD %.3f V", g_dev.vdd);
  d += L"   |   HMI " + (g_dev.hmi.empty() ? std::wstring(L"--") : g_dev.hmi);
  setText(g_lvDetail, d);

  for (int i = 0; i < 3; i++)
    setText(g_rudLive[i], std::isnan(g_dev.sensorV) ? L"Sensor now: --" : fmt(L"Sensor now: %.4f V", g_dev.sensorV));
  if (g_dev.option == 1) setText(g_fNow, L"");
  else if (std::isnan(g_dev.floatV)) setText(g_fNow, L"Float sensor now: --");
  else
    setText(g_fNow, fmt(L"Float sensor now: %.4f V  (~%.1f \x03A9)   level %d", g_dev.floatV, g_dev.floatOhm,
                        g_dev.level < 0 ? 0 : g_dev.level));

  for (int i = 0; i < LEVELS; i++) {
    std::wstring t = fmt(L"Level %d  (%d%%)%ls", i + 1, (int)(i * 100.0 / (LEVELS - 1) + 0.5), (g_dev.level == i + 1) ? L"  \x25C0" : L"");
    setText(g_levelLbl[i], t);
  }

  std::wstring info = L"Firmware: " + (g_dev.fw.empty() ? std::wstring(L"(unknown - press Status)") : g_dev.fw);
  setText(g_gInfo, info);
}

static void updateEnableState() {
  const bool on = isConnected();
  for (auto& c : g_ctls)
    if (c.dev) EnableWindow(c.h, on);
  if (on && g_dev.option == 1)
    for (HWND h : g_floatCtls) EnableWindow(h, FALSE);
  ShowWindow(g_fOptionNote, (g_dev.option == 1 && g_curPage == PAGE_FLOAT) ? SW_SHOW : SW_HIDE);
  setText(g_connect, on ? L"Disconnect" : L"Connect");
  EnableWindow(g_port, !on);
  EnableWindow(GetDlgItem(g_main, ID_REFRESH), !on);
  setText(g_connStatus, on ? (L"Connected to " + g_comName) : L"Not connected");
}

static void showPage(int page) {
  g_curPage = page;
  for (auto& c : g_ctls)
    if (c.page >= 0) ShowWindow(c.h, c.page == page ? SW_SHOW : SW_HIDE);
  updateEnableState();
}

// -----------------------------------------------------------------------------
//  Parse device output into fields
// -----------------------------------------------------------------------------
static void setEditNum(int id, const wchar_t* f, double v) {
  HWND h = GetDlgItem(g_main, id);
  if (GetFocus() == h) return;   // do not overwrite what the user is typing
  setText(h, fmt(f, v));
}

static std::string trim(const std::string& s) {
  size_t a = s.find_first_not_of(" \t");
  if (a == std::string::npos) return "";
  size_t b = s.find_last_not_of(" \t");
  return s.substr(a, b - a + 1);
}

static bool startsWith(const std::string& s, const char* p) { return s.compare(0, strlen(p), p) == 0; }

static void parseLine(const std::string& raw) {
  const std::string s = trim(raw);
  float a, b, c, d;
  int n, m, p;
  unsigned long ul1, ul2;
  char w1[32], w2[32];

  // ---- [MON] periodic line ----
  if (startsWith(s, "[MON]")) {
    const char* q;
    if ((q = strstr(s.c_str(), "V0=")))  g_dev.sensorV = (float)atof(q + 3);
    if ((q = strstr(s.c_str(), "rud=")))  g_dev.rudder = (float)atof(q + 4);
    if ((q = strstr(s.c_str(), "V1=")))  g_dev.floatV = (float)atof(q + 3);
    if ((q = strstr(s.c_str(), " R=")))  g_dev.floatOhm = (float)atof(q + 3);
    if ((q = strstr(s.c_str(), " L=")) && sscanf(q + 3, "%d %d", &n, &m) == 2) { g_dev.level = n; g_dev.percent = m; }
    if ((q = strstr(s.c_str(), "VDD=")))  g_dev.vdd = (float)atof(q + 4);
    if ((q = strstr(s.c_str(), "HMI ")) && sscanf(q + 4, "%31s", w1) == 1) g_dev.hmi = strcmp(w1, "live") == 0 ? L"LIVE" : L"SYNC";
    if ((q = strstr(s.c_str(), "alarms ")))  g_dev.alarms = atoi(q + 7);
    updateLive();
    return;
  }

  // ---- STATUS block ----
  if (startsWith(s, "------------------------------ STATUS")) { g_dev.activeAlarms.clear(); return; }
  if (startsWith(s, "Firmware ")) {
    g_dev.fw = widen(s.substr(9));
    const char* q = strstr(s.c_str(), "OPTION ");
    if (q) g_dev.option = atoi(q + 7);
    updateLive();
    updateEnableState();
    return;
  }
  if (sscanf(s.c_str(), PAT_UPTIME, &ul1, w1) == 2) {
    g_dev.hmi = strcmp(w1, "LIVE") == 0 ? L"LIVE" : L"SYNC";
    updateLive();
    return;
  }
  if (sscanf(s.c_str(), PAT_SUPPLY, &a, &b, w1) == 3) {
    g_dev.vdd = a;
    setText(g_gRatio, fmt(L"Ratiometric correction is %hs", w1));
    updateLive();
    return;
  }
  if (sscanf(s.c_str(), PAT_SENSOR, &a, &b, &c) == 3) {
    g_dev.sensorV = a;
    g_dev.rudder = c;
    updateLive();
    return;
  }
  if (sscanf(s.c_str(), PAT_FLOAT, &a, &b, &n, &m, &p) == 5) {
    g_dev.floatV = a; g_dev.floatOhm = b; g_dev.level = n; g_dev.percent = p;
    updateLive();
    return;
  }
  if (startsWith(s, "HYDRAULIC OIL: disabled")) { g_dev.option = 1; updateLive(); updateEnableState(); return; }

  // ---- rudder calibration ----
  if (sscanf(s.c_str(), PAT_RUDDER_CAL, &a, &b, &c) == 3) {
    setEditNum(ID_R_CENTRE_V, L"%.4f", a);
    setEditNum(ID_R_MAX_V, L"%.4f", b);
    setEditNum(ID_R_MIN_V, L"%.4f", c);
    return;
  }
  if (sscanf(s.c_str(), PAT_RUDDER_WIRE, &a, &b, &c) == 3) {
    setEditNum(ID_R_SHORT_V, L"%.3f", a);
    setEditNum(ID_R_OPEN_V, L"%.3f", b);
    setEditNum(ID_A_RUDDER, L"%.1f", c);
    return;
  }

  // ---- meter ----
  if (sscanf(s.c_str(), PAT_METER, &a, &b, &n, &c) == 4) {
    setEditNum(ID_M_CENTRE, L"%.1f", a);
    setEditNum(ID_M_SCALE, L"%.2f", b);
    SendDlgItemMessageW(g_main, ID_M_DIR, CB_SETCURSEL, n < 0 ? 1 : 0, 0);
    setEditNum(ID_M_LIMIT, L"%.0f", c);
    g_dev.meterLimit = c;
    int lim = (int)(c + 0.5f);
    SendDlgItemMessageW(g_main, ID_M_TRACK, TBM_SETRANGE, TRUE, MAKELPARAM(-lim, lim));
    setText(g_mTrackMin, fmt(L"-%d\x00B0", lim));
    setText(g_mTrackMax, fmt(L"+%d\x00B0", lim));
    return;
  }

  // ---- float level table:  "  7   0.5180     95.0    50 %" ----
  if (sscanf(s.c_str(), PAT_LEVEL_ROW, &n, &a, &b, &m) == 4 && n >= 1 && n <= LEVELS && s.find('%') != std::string::npos) {
    setEditNum(ID_F_LEVEL_EDIT + n - 1, L"%.4f", a);
    if (s.find("<== now") != std::string::npos) { g_dev.level = n; updateLive(); }
    return;
  }
  if (sscanf(s.c_str(), PAT_LEVEL_SET, &n, w1, &a) == 3 && n >= 1 && n <= LEVELS) {
    setEditNum(ID_F_LEVEL_EDIT + n - 1, L"%.4f", a);
    return;
  }
  if (sscanf(s.c_str(), PAT_FLOAT_WIRE, &a, &b, &n) == 3) {
    setEditNum(ID_F_SHORT_V, L"%.3f", a);
    setEditNum(ID_F_OPEN_V, L"%.3f", b);
    SendDlgItemMessageW(g_main, ID_A_LOWLEVEL, CB_SETCURSEL, n, 0);
    return;
  }

  // ---- buzzer ----
  if (sscanf(s.c_str(), PAT_BUZZER_STATUS, w1, &ul1, &ul2) == 3 ||
      sscanf(s.c_str(), PAT_BUZZER_SHOW, w1, &ul1, &ul2) == 3) {
    setEditNum(ID_A_ON, L"%.0f", (double)ul1);
    setEditNum(ID_A_OFF, L"%.0f", (double)ul2);
    const bool en = (w1[0] == 'e' || w1[0] == 'E');
    setText(g_aState, en ? L"Buzzer is ENABLED" : L"Buzzer is DISABLED");
    return;
  }

  // ---- general ----
  if (sscanf(s.c_str(), PAT_RATIO_QUERY, w1) == 1 || sscanf(s.c_str(), PAT_RATIO_SET, w1) == 1) {
    setText(g_gRatio, fmt(L"Ratiometric correction is %hs", w1));
    return;
  }
  if (sscanf(s.c_str(), PAT_MON_EVERY, &ul1) == 1) {
    setText(g_gMon, fmt(L"Monitor line: every %lu ms", ul1));
    setEditNum(ID_G_MON_MS, L"%.0f", (double)ul1);
    return;
  }
  if (startsWith(s, "Monitor OFF")) { setText(g_gMon, L"Monitor line: OFF"); return; }

  // ---- alarms ----
  auto refreshAlarmList = [] {
    HWND lb = GetDlgItem(g_main, ID_A_LIST);
    SendMessageW(lb, LB_RESETCONTENT, 0, 0);
    for (auto& t : g_dev.activeAlarms) SendMessageW(lb, LB_ADDSTRING, 0, (LPARAM)widen(t).c_str());
    if (g_dev.activeAlarms.empty()) SendMessageW(lb, LB_ADDSTRING, 0, (LPARAM)L"(no active alarms)");
    g_dev.alarms = (int)g_dev.activeAlarms.size();
    updateLive();
  };
  if (startsWith(s, "ALARM  : ")) { g_dev.activeAlarms.insert(s.substr(9)); refreshAlarmList(); return; }
  if (startsWith(s, "CLEARED: ")) { g_dev.activeAlarms.erase(s.substr(9)); refreshAlarmList(); return; }
  if (startsWith(s, "ALARM: ")) {
    std::string t = s.substr(7);
    size_t k = t.find(" (acknowledged)");
    if (k != std::string::npos) t = t.substr(0, k) + "  [acknowledged]";
    g_dev.activeAlarms.insert(t);
    refreshAlarmList();
    return;
  }
  if (startsWith(s, "No active alarms.")) { g_dev.activeAlarms.clear(); refreshAlarmList(); return; }
  (void)d; (void)w2;
}

// -----------------------------------------------------------------------------
//  Command handlers
// -----------------------------------------------------------------------------
static void cmdNum(const char* prefix, int id, double lo, double hi, const char* f, const wchar_t* what) {
  double v;
  if (!readNumber(id, lo, hi, v, what)) return;
  char num[32];
  snprintf(num, sizeof(num), f, v);
  sendCmd(std::string(prefix) + " " + num);
}

static void onCommand(int id, int code) {
  if (code != BN_CLICKED) return;   // ignore edit / combo-box notifications
  // level rows
  if (id >= ID_F_LEVEL_REC && id < ID_F_LEVEL_REC + LEVELS) {
    sendCmd(fmtA("LEVEL %d", id - ID_F_LEVEL_REC + 1));
    return;
  }
  if (id >= ID_F_LEVEL_SET && id < ID_F_LEVEL_SET + LEVELS) {
    int n = id - ID_F_LEVEL_SET + 1;
    cmdNum(fmtA("LEVEL %d", n).c_str(), ID_F_LEVEL_EDIT + n - 1, 0, 2.1, "%.4f", fmt(L"Level %d voltage", n).c_str());
    return;
  }

  switch (id) {
    // ---------- connection ----------
    case ID_REFRESH: refreshPorts(); break;
    case ID_CONNECT:
      if (isConnected()) {
        closePort();
        appendLog(L"--- disconnected ---");
      } else {
        std::wstring port = portFromCombo();
        if (port.empty()) { msgError(L"Select a COM port first."); break; }
        std::wstring err;
        if (!openPort(port, err)) { msgError(port + L": " + err); break; }
        g_comName = port;
        saveLastPort(port);
        appendLog(L"--- connected to " + port + L" ---");
        SetTimer(g_main, TIMER_AFTER_CONNECT, 400, nullptr);   // then read the status
      }
      updateEnableState();
      break;

    // ---------- console ----------
    case ID_SEND: {
      std::string c = trim(narrow(getText(g_cmd)));
      if (!c.empty() && sendCmd(c)) SetWindowTextW(g_cmd, L"");
      SetFocus(g_cmd);
      break;
    }
    case ID_CLEARLOG: SetWindowTextW(g_log, L""); break;
    case ID_SAVELOG: saveLog(); break;

    // ---------- rudder ----------
    case ID_R_CENTRE:
      if (confirm(L"Is the rudder amidships (sensor at 180\x00B0)?\n\nThe current sensor position will be stored as the CENTRE (0\x00B0).")) sendCmd("CENTRE");
      break;
    case ID_R_MAX:
      if (confirm(L"Is the rudder at +45\x00B0 (sensor at 225\x00B0)?\n\nThe current sensor position will be stored as MAX (+45\x00B0).")) sendCmd("MAX");
      break;
    case ID_R_MIN:
      if (confirm(L"Is the rudder at -45\x00B0 (sensor at 135\x00B0)?\n\nThe current sensor position will be stored as MIN (-45\x00B0).")) sendCmd("MIN");
      break;
    case ID_R_SET_CENTRE: cmdNum("ANGLE CENTRE", ID_R_CENTRE_V, 0, 4.0, "%.4f", L"Centre voltage"); break;
    case ID_R_SET_MAX:    cmdNum("ANGLE MAX", ID_R_MAX_V, 0, 4.0, "%.4f", L"Max (+45\x00B0) voltage"); break;
    case ID_R_SET_MIN:    cmdNum("ANGLE MIN", ID_R_MIN_V, 0, 4.0, "%.4f", L"Min (-45\x00B0) voltage"); break;
    case ID_R_SET_SHORT:  cmdNum("ANGLE SHORTV", ID_R_SHORT_V, 0, 4.0, "%.3f", L"Short-circuit threshold"); break;
    case ID_R_SET_OPEN:   cmdNum("ANGLE OPENV", ID_R_OPEN_V, 0, 4.0, "%.3f", L"Open-circuit threshold"); break;
    case ID_R_READ: sendCmd("STATUS"); break;
    case ID_R_DEFAULTS:
      if (confirm(L"Restore the DEFAULT rudder calibration?\n\nYour CENTRE / MAX / MIN calibration will be lost.")) sendCmd("DEFAULTS ANGLE");
      break;

    // ---------- float ----------
    case ID_F_SET_SHORT: cmdNum("SHORTV", ID_F_SHORT_V, 0, 2.1, "%.3f", L"Short-circuit threshold"); break;
    case ID_F_SET_OPEN:  cmdNum("OPENV", ID_F_OPEN_V, 0, 2.1, "%.3f", L"Open-circuit threshold"); break;
    case ID_F_READ: sendCmd("LEVELS"); break;
    case ID_F_DEFAULTS:
      if (confirm(L"Restore the DEFAULT float level table?\n\nAll 13 calibrated levels will be lost.")) sendCmd("DEFAULTS LEVEL");
      break;

    // ---------- meter ----------
    case ID_M_SET_CENTRE: cmdNum("METER CENTRE", ID_M_CENTRE, 0, 359, "%.1f", L"Pointer centre"); break;
    case ID_M_SET_SCALE:  cmdNum("METER SCALE", ID_M_SCALE, 0.1, 4.0, "%.2f", L"Pointer scale"); break;
    case ID_M_SET_DIR: {
      int sel = (int)SendDlgItemMessageW(g_main, ID_M_DIR, CB_GETCURSEL, 0, 0);
      sendCmd(sel == 1 ? "METER DIR -1" : "METER DIR 1");
      break;
    }
    case ID_M_SET_LIMIT: cmdNum("METER LIMIT", ID_M_LIMIT, 5, 90, "%.0f", L"Rudder limit"); break;
    case ID_M_SHOW: sendCmd("METER"); break;
    case ID_M_DEFAULTS:
      if (confirm(L"Restore the DEFAULT pointer mapping (centre 0, scale 2.0, normal direction, limit 45)?")) sendCmd("DEFAULTS METER");
      break;
    case ID_M_TEST: {
      int v = (int)SendDlgItemMessageW(g_main, ID_M_TRACK, TBM_GETPOS, 0, 0);
      sendCmd(fmtA("TEST GUI %d", v));
      break;
    }
    case ID_M_ZERO:
      SendDlgItemMessageW(g_main, ID_M_TRACK, TBM_SETPOS, TRUE, 0);
      setText(g_mTrackLbl, L"Test angle: +0\x00B0");
      sendCmd("TEST GUI 0");
      break;
    case ID_M_SWEEP: sendCmd("SWEEP"); break;
    case ID_M_AUTO: sendCmd("AUTO"); break;
    case ID_M_HOME: sendCmd("HOME"); break;

    // ---------- alarms ----------
    case ID_A_APPLY: {
      double on, off;
      if (!readNumber(ID_A_ON, 50, 60000, on, L"Buzzer ON time (ms)")) break;
      if (!readNumber(ID_A_OFF, 50, 60000, off, L"Buzzer OFF time (ms)")) break;
      sendCmd(fmtA("BUZZER %d %d", (int)on, (int)off));
      break;
    }
    case ID_A_ENABLE: sendCmd("BUZZER ENABLE"); break;
    case ID_A_DISABLE: sendCmd("BUZZER DISABLE"); break;
    case ID_A_TEST: sendCmd("BUZZER TEST"); break;
    case ID_A_SHOW: sendCmd("BUZZER"); break;
    case ID_A_SET_RUDDER: cmdNum("ALARM RUDDER", ID_A_RUDDER, 1, 90, "%.1f", L"Rudder over-limit alarm"); break;
    case ID_A_SET_LOWLEVEL: {
      int sel = (int)SendDlgItemMessageW(g_main, ID_A_LOWLEVEL, CB_GETCURSEL, 0, 0);
      if (sel < 0) { msgError(L"Select a level (0 = off)."); break; }
      sendCmd(fmtA("ALARM LOWLEVEL %d", sel));
      break;
    }
    case ID_A_REFRESH:
      g_dev.activeAlarms.clear();
      sendCmd("ALARMS");
      break;
    case ID_A_ACK: sendCmd("ACK"); break;

    // ---------- general ----------
    case ID_G_STATUS: sendCmd("STATUS"); break;
    case ID_G_RAW: sendCmd("RAW"); break;
    case ID_G_HELP: sendCmd("HELP"); break;
    case ID_G_MON_ON: cmdNum("MON", ID_G_MON_MS, 100, 600000, "%.0f", L"Monitor interval (ms)"); break;
    case ID_G_MON_OFF: sendCmd("MON OFF"); break;
    case ID_G_RATIO_ON: sendCmd("RATIO ON"); break;
    case ID_G_RATIO_OFF:
      if (confirm(L"Switch ratiometric (VDD) correction OFF?\n\nCheck the calibration afterwards.")) sendCmd("RATIO OFF");
      break;
    case ID_G_SAVE: sendCmd("SAVE"); break;
    case ID_G_LOAD: sendCmd("LOAD"); break;
    case ID_G_DEFAULTS_ALL:
      if (confirm(L"Reset EVERYTHING to factory defaults?\n\nAll rudder and float calibration, meter, alarm and buzzer settings will be lost."))
        sendCmd("DEFAULTS ALL");
      break;
  }
}

// -----------------------------------------------------------------------------
//  UI construction
// -----------------------------------------------------------------------------
static HWND mk(const wchar_t* cls, const wchar_t* text, DWORD style, int x, int y, int w, int h, int id, int page,
               bool dev, HFONT font = nullptr, DWORD exStyle = 0) {
  HWND hw = CreateWindowExW(exStyle, cls, text, WS_CHILD | style | (page < 0 || page == 0 ? WS_VISIBLE : 0), S(x), S(y),
                            S(w), S(h), g_main, (HMENU)(INT_PTR)id, g_inst, nullptr);
  SendMessageW(hw, WM_SETFONT, (WPARAM)(font ? font : g_font), TRUE);
  g_ctls.push_back({hw, page, dev});
  return hw;
}

static HWND label(const wchar_t* t, int x, int y, int w, int h, int page, HFONT f = nullptr, DWORD st = 0) {
  return mk(L"STATIC", t, SS_LEFT | st, x, y, w, h, -1, page, false, f);
}
static HWND button(const wchar_t* t, int x, int y, int w, int h, int id, int page, bool dev = true) {
  return mk(L"BUTTON", t, BS_PUSHBUTTON | WS_TABSTOP, x, y, w, h, id, page, dev);
}
static HWND edit(int x, int y, int w, int id, int page, const wchar_t* t = L"") {
  return mk(L"EDIT", t, ES_AUTOHSCROLL | WS_TABSTOP, x, y, w, 23, id, page, true, nullptr, WS_EX_CLIENTEDGE);
}
static HWND group(const wchar_t* t, int x, int y, int w, int h, int page) {
  return mk(L"BUTTON", t, BS_GROUPBOX, x, y, w, h, -1, page, false, g_fontBold);
}

// page origin inside the tab control
constexpr int PX = 20, PY = 126;

static void buildRudderPage() {
  const int P = PAGE_RUDDER;
  int x = PX, y = PY;
  group(L"1.  Capture the calibration points  (move the rudder there first)", x, y, 600, 150, P);
  const wchar_t* btn[3] = {L"Record CENTRE  (0\x00B0)", L"Record MAX  (+45\x00B0)", L"Record MIN  (-45\x00B0)"};
  const wchar_t* tip[3] = {L"Rudder amidships  \x2192  sensor 180\x00B0", L"Rudder full +45\x00B0  \x2192  sensor 225\x00B0",
                           L"Rudder full -45\x00B0  \x2192  sensor 135\x00B0"};
  const int ids[3] = {ID_R_CENTRE, ID_R_MAX, ID_R_MIN};
  for (int i = 0; i < 3; i++) {
    int yy = y + 26 + i * 38;
    button(btn[i], x + 14, yy, 170, 30, ids[i], P);
    label(tip[i], x + 196, yy + 7, 230, 20, P);
    g_rudLive[i] = label(L"Sensor now: --", x + 432, yy + 7, 160, 20, P);
  }
  label(L"Do CENTRE first, then MAX and MIN. Each capture is averaged, checked, saved to flash and shown on the HMI at once.",
        x + 620, y + 10, 340, 60, P, g_fontSmall);
  button(L"Read values from device", x + 620, y + 76, 200, 28, ID_R_READ, P);
  button(L"Restore default calibration", x + 620, y + 112, 200, 28, ID_R_DEFAULTS, P);

  y += 162;
  group(L"2.  Or type the voltages in", x, y, 600, 118, P);
  struct Row { const wchar_t* l; int e, b; } rows[5] = {
      {L"CENTRE (0\x00B0)  V", ID_R_CENTRE_V, ID_R_SET_CENTRE}, {L"MAX (+45\x00B0)  V", ID_R_MAX_V, ID_R_SET_MAX},
      {L"MIN (-45\x00B0)  V", ID_R_MIN_V, ID_R_SET_MIN},       {L"Short circuit below  V", ID_R_SHORT_V, ID_R_SET_SHORT},
      {L"Open circuit above  V", ID_R_OPEN_V, ID_R_SET_OPEN}};
  for (int i = 0; i < 5; i++) {
    int col = i < 3 ? 0 : 1, row = i < 3 ? i : i - 3;
    int xx = x + 14 + col * 300, yy = y + 24 + row * 30;
    label(rows[i].l, xx, yy + 3, 140, 20, P);
    edit(xx + 140, yy, 80, rows[i].e, P);
    button(L"Set", xx + 226, yy - 1, 50, 25, rows[i].b, P);
  }
}

static void buildFloatPage() {
  const int P = PAGE_FLOAT;
  int x = PX, y = PY;
  g_fNow = label(L"Float sensor now: --", x, y, 600, 20, P, g_fontBold);
  label(L"Move the float to a level and press Record, or type a voltage and press Set. Level 1 = empty, 13 = full.",
        x, y + 22, 640, 20, P, g_fontSmall);
  for (int i = 0; i < LEVELS; i++) {
    int col = i < 7 ? 0 : 1, row = i < 7 ? i : i - 7;
    int xx = x + col * 330, yy = y + 46 + row * 31;
    g_levelLbl[i] = label(L"", xx, yy + 4, 110, 20, P);
    HWND e = edit(xx + 112, yy, 74, ID_F_LEVEL_EDIT + i, P);
    HWND r = button(L"Record", xx + 192, yy - 1, 62, 25, ID_F_LEVEL_REC + i, P);
    HWND s = button(L"Set", xx + 258, yy - 1, 46, 25, ID_F_LEVEL_SET + i, P);
    g_levelEdit[i] = e;
    g_floatCtls.push_back(e); g_floatCtls.push_back(r); g_floatCtls.push_back(s);
  }
  int xx = x + 680;
  group(L"Wire fault thresholds", xx, y + 40, 280, 96, P);
  label(L"Short circuit below  V", xx + 12, y + 66, 140, 20, P);
  g_floatCtls.push_back(edit(xx + 150, y + 63, 64, ID_F_SHORT_V, P));
  g_floatCtls.push_back(button(L"Set", xx + 220, y + 62, 48, 25, ID_F_SET_SHORT, P));
  label(L"Open circuit above  V", xx + 12, y + 98, 140, 20, P);
  g_floatCtls.push_back(edit(xx + 150, y + 95, 64, ID_F_OPEN_V, P));
  g_floatCtls.push_back(button(L"Set", xx + 220, y + 94, 48, 25, ID_F_SET_OPEN, P));
  g_floatCtls.push_back(button(L"Read level table from device", xx, y + 150, 280, 28, ID_F_READ, P));
  g_floatCtls.push_back(button(L"Restore default level table", xx, y + 186, 280, 28, ID_F_DEFAULTS, P));
  g_fOptionNote = label(L"This device runs firmware Option 1 (rudder angle only):\nthe oil level function is disabled.",
                        xx, y + 226, 280, 40, P, g_fontBold);
}

static void buildMeterPage() {
  const int P = PAGE_METER;
  int x = PX, y = PY;
  group(L"Pointer mapping  (z0 meter + z1 boat graphic)", x, y, 420, 196, P);
  label(L"Pointer value at rudder 0", x + 14, y + 29, 170, 20, P);
  edit(x + 190, y + 26, 70, ID_M_CENTRE, P);
  button(L"Set", x + 266, y + 25, 50, 25, ID_M_SET_CENTRE, P);
  label(L"(default 0 = 360)", x + 322, y + 29, 96, 20, P, g_fontSmall);
  label(L"Pointer deg per rudder deg", x + 14, y + 61, 170, 20, P);
  edit(x + 190, y + 58, 70, ID_M_SCALE, P);
  button(L"Set", x + 266, y + 57, 50, 25, ID_M_SET_SCALE, P);
  label(L"(default 2.0)", x + 322, y + 61, 96, 20, P, g_fontSmall);
  label(L"Direction", x + 14, y + 93, 170, 20, P);
  HWND dir = mk(L"COMBOBOX", L"", CBS_DROPDOWNLIST | WS_TABSTOP | WS_VSCROLL, x + 190, y + 89, 70, 200, ID_M_DIR, P, true);
  SendMessageW(dir, CB_ADDSTRING, 0, (LPARAM)L"Normal");
  SendMessageW(dir, CB_ADDSTRING, 0, (LPARAM)L"Reversed");
  SendMessageW(dir, CB_SETCURSEL, 0, 0);
  button(L"Set", x + 266, y + 89, 50, 25, ID_M_SET_DIR, P);
  label(L"Rudder limit (clamp) deg", x + 14, y + 125, 170, 20, P);
  edit(x + 190, y + 122, 70, ID_M_LIMIT, P);
  button(L"Set", x + 266, y + 121, 50, 25, ID_M_SET_LIMIT, P);
  label(L"(default 45)", x + 322, y + 125, 96, 20, P, g_fontSmall);
  button(L"Show mapping", x + 14, y + 158, 140, 27, ID_M_SHOW, P);
  button(L"Restore defaults", x + 164, y + 158, 140, 27, ID_M_DEFAULTS, P);
  label(L"Defaults:  -45\x00B0 \x2192 270,  0\x00B0 \x2192 360   |   0\x00B0 \x2192 0,  +45\x00B0 \x2192 90", x, y + 204, 420, 20, P, g_fontSmall);

  int xx = x + 440;
  group(L"HMI display test", xx, y, 520, 196, P);
  g_mTrackLbl = label(L"Test angle: +0\x00B0", xx + 14, y + 26, 200, 20, P, g_fontBold);
  HWND tb = mk(TRACKBAR_CLASSW, L"", TBS_AUTOTICKS | TBS_HORZ | WS_TABSTOP, xx + 10, y + 48, 500, 34, ID_M_TRACK, P, true);
  SendMessageW(tb, TBM_SETRANGE, TRUE, MAKELPARAM(-45, 45));
  SendMessageW(tb, TBM_SETTICFREQ, 5, 0);
  SendMessageW(tb, TBM_SETPAGESIZE, 0, 5);
  SendMessageW(tb, TBM_SETPOS, TRUE, 0);
  g_mTrackMin = label(L"-45\x00B0", xx + 14, y + 84, 40, 18, P, g_fontSmall);
  label(L"0\x00B0", xx + 254, y + 84, 30, 18, P, g_fontSmall);
  g_mTrackMax = label(L"+45\x00B0", xx + 474, y + 84, 40, 18, P, g_fontSmall);
  HWND live = mk(L"BUTTON", L"Send while sliding", BS_AUTOCHECKBOX | WS_TABSTOP, xx + 220, y + 24, 160, 22, ID_M_TRACK_LIVE, P, true);
  SendMessageW(live, BM_SETCHECK, BST_CHECKED, 0);
  button(L"Show this angle", xx + 14, y + 110, 150, 30, ID_M_TEST, P);
  button(L"Centre (0\x00B0)", xx + 174, y + 110, 110, 30, ID_M_ZERO, P);
  button(L"Sweep test", xx + 294, y + 110, 100, 30, ID_M_SWEEP, P);
  button(L"AUTO (normal)", xx + 404, y + 110, 106, 30, ID_M_AUTO, P);
  button(L"Re-sync HMI  (HOME)", xx + 14, y + 152, 180, 30, ID_M_HOME, P);
  label(L"Press AUTO to return to live rudder tracking.", xx + 204, y + 159, 300, 20, P, g_fontSmall);
}

static void buildAlarmPage() {
  const int P = PAGE_ALARM;
  int x = PX, y = PY;
  group(L"HMI buzzer pattern  (repeats while an alarm is active)", x, y, 440, 156, P);
  label(L"ON time (ms)", x + 14, y + 29, 90, 20, P);
  edit(x + 104, y + 26, 70, ID_A_ON, P, L"1000");
  label(L"OFF time (ms)", x + 190, y + 29, 90, 20, P);
  edit(x + 280, y + 26, 70, ID_A_OFF, P, L"2000");
  button(L"Apply", x + 360, y + 25, 66, 25, ID_A_APPLY, P);
  button(L"Enable buzzer", x + 14, y + 62, 130, 28, ID_A_ENABLE, P);
  button(L"Disable buzzer", x + 152, y + 62, 130, 28, ID_A_DISABLE, P);
  button(L"Test beep", x + 290, y + 62, 136, 28, ID_A_TEST, P);
  g_aState = label(L"Buzzer: --", x + 14, y + 102, 200, 20, P, g_fontBold);
  button(L"Read settings", x + 290, y + 98, 136, 28, ID_A_SHOW, P);
  label(L"Range 50..60000 ms. New timing applies at once.", x + 14, y + 128, 400, 20, P, g_fontSmall);

  y += 168;
  group(L"Alarm thresholds", x, y, 440, 92, P);
  label(L"Rudder over-limit alarm above  deg", x + 14, y + 29, 220, 20, P);
  edit(x + 240, y + 26, 60, ID_A_RUDDER, P);
  button(L"Set", x + 306, y + 25, 50, 25, ID_A_SET_RUDDER, P);
  label(L"Low oil alarm at level \x2264", x + 14, y + 61, 220, 20, P);
  HWND ll = mk(L"COMBOBOX", L"", CBS_DROPDOWNLIST | WS_TABSTOP | WS_VSCROLL, x + 240, y + 57, 60, 300, ID_A_LOWLEVEL, P, true);
  SendMessageW(ll, CB_ADDSTRING, 0, (LPARAM)L"off");
  for (int i = 1; i <= LEVELS; i++) SendMessageW(ll, CB_ADDSTRING, 0, (LPARAM)fmt(L"%d", i).c_str());
  SendMessageW(ll, CB_SETCURSEL, 2, 0);
  HWND sl = button(L"Set", x + 306, y + 57, 50, 25, ID_A_SET_LOWLEVEL, P);
  g_floatCtls.push_back(ll);
  g_floatCtls.push_back(sl);

  int xx = x + 460;
  group(L"Active alarms", xx, y - 168, 500, 260, P);
  mk(L"LISTBOX", L"", LBS_NOINTEGRALHEIGHT | WS_VSCROLL | WS_BORDER, xx + 14, y - 142, 472, 160, ID_A_LIST, P, false);
  button(L"Refresh list", xx + 14, y + 28, 150, 30, ID_A_REFRESH, P);
  button(L"Acknowledge  (silence buzzer)", xx + 176, y + 28, 230, 30, ID_A_ACK, P);
}

static void buildGeneralPage() {
  const int P = PAGE_GENERAL;
  int x = PX, y = PY;
  group(L"Device information", x, y, 460, 120, P);
  g_gInfo = label(L"Firmware: --", x + 14, y + 26, 430, 20, P, g_fontBold);
  button(L"Full status", x + 14, y + 56, 130, 30, ID_G_STATUS, P);
  button(L"Raw ADC voltages", x + 154, y + 56, 140, 30, ID_G_RAW, P);
  button(L"Command list", x + 304, y + 56, 140, 30, ID_G_HELP, P);
  label(L"The answers appear in the device console below.", x + 14, y + 94, 430, 20, P, g_fontSmall);

  y += 132;
  group(L"Live monitor line  (updates the top panel)", x, y, 460, 92, P);
  label(L"Interval (ms)", x + 14, y + 29, 90, 20, P);
  edit(x + 104, y + 26, 70, ID_G_MON_MS, P, L"500");
  button(L"Start", x + 184, y + 25, 80, 25, ID_G_MON_ON, P);
  button(L"Stop", x + 272, y + 25, 80, 25, ID_G_MON_OFF, P);
  g_gMon = label(L"Monitor line: --", x + 14, y + 60, 430, 20, P);

  int xx = x + 480;
  group(L"Supply correction", xx, y - 132, 480, 92, P);
  g_gRatio = label(L"Ratiometric correction: --", xx + 14, y - 106, 450, 20, P, g_fontBold);
  button(L"Ratio ON", xx + 14, y - 80, 110, 28, ID_G_RATIO_ON, P);
  button(L"Ratio OFF", xx + 134, y - 80, 110, 28, ID_G_RATIO_OFF, P);
  label(L"Scales readings to a 3.300 V supply using AIN3.", xx + 254, y - 76, 220, 36, P, g_fontSmall);

  group(L"Settings in flash", xx, y - 28, 480, 120, P);
  label(L"Every change is saved automatically. These are for completeness.", xx + 14, y - 4, 450, 20, P, g_fontSmall);
  button(L"Save to flash", xx + 14, y + 20, 140, 30, ID_G_SAVE, P);
  button(L"Reload from flash", xx + 164, y + 20, 140, 30, ID_G_LOAD, P);
  button(L"FACTORY DEFAULTS (all)", xx + 14, y + 56, 290, 30, ID_G_DEFAULTS_ALL, P);
}

static void buildUi() {
  // ---------- connection ----------
  group(L"Device connection", 8, 6, 470, 86, PAGE_ALWAYS);
  label(L"COM port", 22, 34, 60, 20, PAGE_ALWAYS);
  g_port = mk(L"COMBOBOX", L"", CBS_DROPDOWN | CBS_AUTOHSCROLL | WS_TABSTOP | WS_VSCROLL, 84, 30, 230, 300, ID_PORT,
              PAGE_ALWAYS, false);
  button(L"Refresh", 320, 29, 64, 26, ID_REFRESH, PAGE_ALWAYS, false);
  g_connect = button(L"Connect", 390, 29, 78, 26, ID_CONNECT, PAGE_ALWAYS, false);
  g_connStatus = label(L"Not connected", 22, 62, 440, 20, PAGE_ALWAYS, g_fontBold);

  // ---------- live panel ----------
  group(L"Live readings", 486, 6, 506, 86, PAGE_ALWAYS);
  label(L"Rudder", 500, 26, 60, 18, PAGE_ALWAYS, g_fontSmall);
  g_lvRudder = label(L"--", 500, 40, 120, 30, PAGE_ALWAYS, g_fontBig);
  label(L"Oil level", 640, 26, 90, 18, PAGE_ALWAYS, g_fontSmall);
  g_lvOil = label(L"--", 640, 40, 190, 30, PAGE_ALWAYS, g_fontBig);
  label(L"Alarms", 860, 26, 60, 18, PAGE_ALWAYS, g_fontSmall);
  g_lvAlarms = label(L"--", 860, 40, 120, 30, PAGE_ALWAYS, g_fontBig);
  g_lvDetail = label(L"", 500, 70, 486, 18, PAGE_ALWAYS, g_fontSmall);

  // ---------- tabs ----------
  g_tab = mk(WC_TABCONTROLW, L"", WS_CLIPSIBLINGS | WS_TABSTOP, 8, 98, 984, 336, ID_TAB, PAGE_ALWAYS, false);
  const wchar_t* tabs[PAGE_COUNT] = {L"  Rudder calibration  ", L"  Oil level (float)  ", L"  HMI meter / test  ",
                                     L"  Alarms / buzzer  ", L"  General  "};
  for (int i = 0; i < PAGE_COUNT; i++) {
    TCITEMW ti = {};
    ti.mask = TCIF_TEXT;
    ti.pszText = (LPWSTR)tabs[i];
    TabCtrl_InsertItem(g_tab, i, &ti);
  }
  buildRudderPage();
  buildFloatPage();
  buildMeterPage();
  buildAlarmPage();
  buildGeneralPage();

  // ---------- console ----------
  label(L"Device console", 10, 440, 200, 18, PAGE_ALWAYS, g_fontBold);
  g_log = mk(L"EDIT", L"", ES_MULTILINE | ES_READONLY | ES_AUTOVSCROLL | WS_VSCROLL | WS_HSCROLL | ES_AUTOHSCROLL, 8, 460,
             984, 196, ID_LOG, PAGE_ALWAYS, false, g_fontMono, WS_EX_CLIENTEDGE);
  SendMessageW(g_log, EM_SETLIMITTEXT, 0, 0);
  g_cmdLbl = label(L"Command", 10, 667, 60, 20, PAGE_ALWAYS);
  g_cmd = mk(L"EDIT", L"", ES_AUTOHSCROLL | WS_TABSTOP, 72, 663, 600, 24, ID_CMD, PAGE_ALWAYS, true, g_fontMono, WS_EX_CLIENTEDGE);
  button(L"Send", 678, 662, 80, 26, ID_SEND, PAGE_ALWAYS);
  button(L"Clear console", 766, 662, 110, 26, ID_CLEARLOG, PAGE_ALWAYS, false);
  button(L"Save log...", 882, 662, 110, 26, ID_SAVELOG, PAGE_ALWAYS, false);

  // bring the tab control to the back so the page controls draw on top of it
  SetWindowPos(g_tab, HWND_BOTTOM, 0, 0, 0, 0, SWP_NOMOVE | SWP_NOSIZE);
  showPage(0);
  updateLive();
}

// Layout that follows the window size: the console grows with the window
static void layout(int cw, int ch) {
  const int minH = S(MIN_CLIENT_H);
  if (ch < minH) ch = minH;
  int logTop = S(460);
  int cmdY = ch - S(37);
  MoveWindow(g_log, S(8), logTop, cw - S(16), cmdY - logTop - S(8), TRUE);
  MoveWindow(g_cmd, S(72), cmdY + S(1), cw - S(72) - S(330), S(24), TRUE);
  HWND send = GetDlgItem(g_main, ID_SEND), clr = GetDlgItem(g_main, ID_CLEARLOG), sv = GetDlgItem(g_main, ID_SAVELOG);
  MoveWindow(send, cw - S(322), cmdY, S(80), S(26), TRUE);
  MoveWindow(clr, cw - S(234), cmdY, S(110), S(26), TRUE);
  MoveWindow(sv, cw - S(118), cmdY, S(110), S(26), TRUE);
  MoveWindow(g_cmdLbl, S(10), cmdY + S(4), S(60), S(20), TRUE);
}

// -----------------------------------------------------------------------------
//  Command edit: Enter sends
// -----------------------------------------------------------------------------
static WNDPROC g_cmdOldProc;
static LRESULT CALLBACK cmdProc(HWND h, UINT m, WPARAM w, LPARAM l) {
  if (m == WM_GETDLGCODE && w == VK_RETURN) return DLGC_WANTALLKEYS;
  if (m == WM_KEYDOWN && w == VK_RETURN) { onCommand(ID_SEND, 0); return 0; }
  if (m == WM_CHAR && (w == '\r' || w == '\n')) return 0;
  return CallWindowProcW(g_cmdOldProc, h, m, w, l);
}

// -----------------------------------------------------------------------------
//  Window procedure
// -----------------------------------------------------------------------------
static HBRUSH g_bgBrush;

static LRESULT CALLBACK wndProc(HWND h, UINT m, WPARAM w, LPARAM l) {
  switch (m) {
    case WM_CREATE: {
      g_main = h;
      buildUi();
      g_cmdOldProc = (WNDPROC)SetWindowLongPtrW(g_cmd, GWLP_WNDPROC, (LONG_PTR)cmdProc);
      refreshPorts();
      appendLog(L"RAI Configurator " APP_VERSION L" - select the device's COM port and press Connect.");
      return 0;
    }
    case WM_SIZE: layout(LOWORD(l), HIWORD(l)); return 0;
    case WM_GETMINMAXINFO: {
      RECT r = {0, 0, S(1000), S(MIN_CLIENT_H)};
      AdjustWindowRectEx(&r, WS_OVERLAPPEDWINDOW, FALSE, 0);
      ((MINMAXINFO*)l)->ptMinTrackSize.x = r.right - r.left;
      ((MINMAXINFO*)l)->ptMinTrackSize.y = r.bottom - r.top;
      return 0;
    }
    case WM_NOTIFY: {
      NMHDR* nh = (NMHDR*)l;
      if (nh->idFrom == ID_TAB && nh->code == TCN_SELCHANGE) showPage(TabCtrl_GetCurSel(g_tab));
      return 0;
    }
    case WM_HSCROLL:
      if ((HWND)l == GetDlgItem(h, ID_M_TRACK)) {
        int v = (int)SendMessageW((HWND)l, TBM_GETPOS, 0, 0);
        setText(g_mTrackLbl, fmt(L"Test angle: %+d\x00B0", v));
        if (LOWORD(w) == TB_ENDTRACK && isConnected() &&
            SendDlgItemMessageW(h, ID_M_TRACK_LIVE, BM_GETCHECK, 0, 0) == BST_CHECKED)
          sendCmd(fmtA("TEST GUI %d", v));
      }
      return 0;
    case WM_COMMAND:
      onCommand(LOWORD(w), HIWORD(w));
      return 0;
    case WM_TIMER:
      if (w == TIMER_AFTER_CONNECT) {
        KillTimer(h, TIMER_AFTER_CONNECT);
        if (isConnected()) {
          sendCmd("STATUS");   // fills every field (STATUS includes the level table)
        }
      }
      return 0;
    case WM_APP_LINE: {
      std::string* s = (std::string*)l;
      appendLog(widen(*s));
      parseLine(*s);
      delete s;
      return 0;
    }
    case WM_APP_PORT_LOST:
      if (isConnected()) {
        closePort();
        updateEnableState();
        appendLog(L"*** Connection lost (device unplugged or reset). Press Connect again.");
      }
      return 0;
    case WM_DEVICECHANGE:
      if (w == DBT_DEVNODES_CHANGED && !isConnected()) refreshPorts();
      return TRUE;
    case WM_CTLCOLORSTATIC: {
      HDC dc = (HDC)w;
      HWND c = (HWND)l;
      SetBkMode(dc, TRANSPARENT);
      SetBkColor(dc, GetSysColor(COLOR_WINDOW));
      if (c == g_lvAlarms) SetTextColor(dc, g_dev.alarms > 0 ? RGB(200, 0, 0) : RGB(0, 130, 0));
      else if (c == g_lvRudder || c == g_lvOil) SetTextColor(dc, RGB(0, 70, 140));
      else if (c == g_fOptionNote) SetTextColor(dc, RGB(200, 0, 0));
      else if (c == g_connStatus) SetTextColor(dc, isConnected() ? RGB(0, 130, 0) : RGB(120, 120, 120));
      return (LRESULT)g_bgBrush;
    }
    case WM_CLOSE:
      closePort();
      DestroyWindow(h);
      return 0;
    case WM_DESTROY:
      PostQuitMessage(0);
      return 0;
  }
  return DefWindowProcW(h, m, w, l);
}

// -----------------------------------------------------------------------------
//  Entry point
// -----------------------------------------------------------------------------
int WINAPI wWinMain(HINSTANCE inst, HINSTANCE, LPWSTR, int show) {
  g_inst = inst;
  INITCOMMONCONTROLSEX icc = {sizeof(icc), ICC_TAB_CLASSES | ICC_BAR_CLASSES | ICC_STANDARD_CLASSES};
  InitCommonControlsEx(&icc);

  HDC sdc = GetDC(nullptr);
  g_dpi = GetDeviceCaps(sdc, LOGPIXELSY);
  ReleaseDC(nullptr, sdc);

  auto mkFont = [](int pt, int weight, const wchar_t* face) {
    return CreateFontW(-MulDiv(pt, g_dpi, 72), 0, 0, 0, weight, 0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, 0, face);
  };
  g_font = mkFont(9, FW_NORMAL, L"Segoe UI");
  g_fontBold = mkFont(9, FW_SEMIBOLD, L"Segoe UI");
  g_fontSmall = mkFont(8, FW_NORMAL, L"Segoe UI");
  g_fontBig = mkFont(15, FW_BOLD, L"Segoe UI");
  g_fontMono = mkFont(9, FW_NORMAL, L"Consolas");
  g_bgBrush = GetSysColorBrush(COLOR_WINDOW);
  g_stopEvent = CreateEventW(nullptr, TRUE, FALSE, nullptr);

  WNDCLASSEXW wc = {};
  wc.cbSize = sizeof(wc);
  wc.lpfnWndProc = wndProc;
  wc.hInstance = inst;
  wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
  wc.hbrBackground = (HBRUSH)(COLOR_WINDOW + 1);
  wc.lpszClassName = L"RaiConfiguratorWnd";
  wc.hIcon = LoadIconW(inst, MAKEINTRESOURCEW(1));
  wc.hIconSm = wc.hIcon;
  RegisterClassExW(&wc);

  // Preferred size 1000 x 720, but never taller/wider than the screen's work area
  RECT r = {0, 0, S(1000), S(720)};
  AdjustWindowRectEx(&r, WS_OVERLAPPEDWINDOW, FALSE, 0);
  RECT wa;
  SystemParametersInfoW(SPI_GETWORKAREA, 0, &wa, 0);
  int ww = r.right - r.left, wh = r.bottom - r.top;
  if (wh > wa.bottom - wa.top) wh = wa.bottom - wa.top;
  if (ww > wa.right - wa.left) ww = wa.right - wa.left;
  int wx = wa.left + ((wa.right - wa.left) - ww) / 2, wy = wa.top + ((wa.bottom - wa.top) - wh) / 2;
  HWND hw = CreateWindowExW(WS_EX_CONTROLPARENT, wc.lpszClassName, APP_TITLE L"  -  Rudder Angle & Oil Level Indicator",
                            WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN, wx, wy, ww, wh, nullptr, nullptr, inst, nullptr);
  ShowWindow(hw, show);
  UpdateWindow(hw);

  MSG msg;
  while (GetMessageW(&msg, nullptr, 0, 0) > 0) {
    if (!IsDialogMessageW(hw, &msg)) {
      TranslateMessage(&msg);
      DispatchMessageW(&msg);
    }
  }
  return (int)msg.wParam;
}
