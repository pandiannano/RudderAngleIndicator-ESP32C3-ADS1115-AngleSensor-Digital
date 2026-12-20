// =============================================================================
//  hmi.cpp
// =============================================================================
#include "hmi.h"
#include <string.h>

Hmi g_hmi;

static HardwareSerial HmiSerial(HMI_UART_NUM);

namespace {
constexpr int NEVER = INT32_MIN;
constexpr uint32_t RESET_IGNORE_AFTER_LIVE_MS = 3000;
}  // namespace

void Hmi::begin() {
  HmiSerial.setTxBufferSize(1024);
  HmiSerial.setRxBufferSize(256);
  HmiSerial.begin(HMI_BAUD, SERIAL_8N1, HMI_RX_PIN, HMI_TX_PIN);
  restartSync("power-on");
}

void Hmi::restartSync(const char* reason) {
  state_ = State::BootSync;
  stateSince_ = millis();
  lastBootSend_ = 0;
  readyAt_ = 0;
  forceRefresh();
  snprintf(lastEvent_, sizeof(lastEvent_), "sync: %s", reason);
}

void Hmi::forceRefresh() {
  sz0_ = sz1_ = sn0_ = sn1_ = sj0_ = NEVER;
  stext_[0] = '\x01';   // never equal to a real text
  stext_[1] = 0;
  scolour_ = NEVER;
}

void Hmi::setRudder(int z0, int z1, int n0) { z0_ = z0; z1_ = z1; n0_ = n0; }
void Hmi::setOil(int n1, int j0) { n1_ = n1; j0_ = j0; }

void Hmi::setText(const char* text, uint16_t colour) {
  // The TJC string delimiter is '"': replace any in the message
  size_t i = 0;
  for (; text[i] && i < sizeof(text_) - 1; i++) text_[i] = (text[i] == '"') ? '\'' : text[i];
  text_[i] = 0;
  colour_ = colour;
}

void Hmi::beep(uint32_t ms) {
  if (!live()) return;
  char b[24];
  snprintf(b, sizeof(b), "beep %lu", (unsigned long)ms);
  send(b);
}

bool Hmi::send(const char* cmd) {
  const size_t n = strlen(cmd);
  if ((size_t)HmiSerial.availableForWrite() < n + 3) return false;   // never block the loop
  HmiSerial.write(reinterpret_cast<const uint8_t*>(cmd), n);
  static const uint8_t end[3] = {0xFF, 0xFF, 0xFF};
  HmiSerial.write(end, 3);
  txBytes_ += n + 3;
  return true;
}

void Hmi::sendBootDefaults() {
  char b[48];
  // Terminate anything half-received (e.g. ESP32 ROM boot text on GPIO21)
  static const uint8_t flush[3] = {0xFF, 0xFF, 0xFF};
  HmiSerial.write(flush, 3);
  snprintf(b, sizeof(b), "z0.val=%d", bootPointer_);               send(b);
  snprintf(b, sizeof(b), "z1.val=%d", bootPointer_);               send(b);
  snprintf(b, sizeof(b), "n0.val=%d", BOOT_DEFAULT_RUDDER_DEG);    send(b);
#if FEATURE_OIL_LEVEL
  snprintf(b, sizeof(b), "n1.val=%d", BOOT_DEFAULT_OIL_VALUE);     send(b);
  snprintf(b, sizeof(b), "j0.val=%d", BOOT_DEFAULT_OIL_VALUE);     send(b);
#elif HIDE_OIL_WIDGETS_IN_RAI_ONLY
  send("vis n1,0");
  send("vis j0,0");
#endif
  snprintf(b, sizeof(b), "t0.txt=\"%s\"", BOOT_TEXT);              send(b);
}

void Hmi::goLive(uint32_t now, const char* why) {
  state_ = State::Live;
  stateSince_ = now;
  forceRefresh();
  lastAngleTx_ = lastOilTx_ = 0;
  lastFullTx_ = now;
  snprintf(lastEvent_, sizeof(lastEvent_), "live: %s", why);
}

// -----------------------------------------------------------------------------
//  Incoming data from the HMI. Frames end with FF FF FF.
//    00 00 00 FF FF FF   HMI has just powered up / reset
//    88 FF FF FF         HMI ready
//    'R''D''Y' FF FF FF  optional custom handshake from the page Postinitialize
//                        event:  printh 52 44 59 FF FF FF
//  Everything else (error codes, touch events) is ignored.
// -----------------------------------------------------------------------------
void Hmi::parseRx(uint32_t now) {
  while (HmiSerial.available()) {
    const uint8_t c = (uint8_t)HmiSerial.read();
    if (c == 0xFF) {
      if (++ffCount_ == 3) {
        onFrame(rx_, rxLen_, now);
        rxLen_ = 0;
        ffCount_ = 0;
      }
      continue;
    }
    // 0xFF bytes that did not complete a terminator are data
    while (ffCount_ && rxLen_ < sizeof(rx_)) { rx_[rxLen_++] = 0xFF; ffCount_--; }
    ffCount_ = 0;
    if (rxLen_ < sizeof(rx_)) rx_[rxLen_++] = c;
    else rxLen_ = 0;   // garbage: resynchronise on the next terminator
  }
}

void Hmi::onFrame(const uint8_t* f, size_t n, uint32_t now) {
  const bool isStartup = (n >= 3 && f[n - 3] == 0x00 && f[n - 2] == 0x00 && f[n - 1] == 0x00);
  const bool isReady   = (n >= 1 && f[n - 1] == 0x88);
  const bool isRdy     = (n >= 3 && memcmp(f + n - 3, "RDY", 3) == 0);

  if (state_ == State::BootSync) {
    if (isRdy) {
      readyAt_ = now;
      snprintf(lastEvent_, sizeof(lastEvent_), "RDY handshake received");
    } else if (isStartup || isReady) {
      snprintf(lastEvent_, sizeof(lastEvent_), isStartup ? "HMI power-up seen" : "HMI 0x88 ready");
    }
    return;
  }

#if HMI_RESYNC_ON_HMI_RESET
  // Live: a power-up / ready message means the HMI has rebooted -> resync.
  // Ignored briefly after going live (the HMI's own boot messages may trail RDY).
  if ((isStartup || isReady || isRdy) && (now - stateSince_) > RESET_IGNORE_AFTER_LIVE_MS) {
    if (isRdy) {
      forceRefresh();   // page was reloaded: just re-send everything
      snprintf(lastEvent_, sizeof(lastEvent_), "page reload -> refresh");
    } else {
      restartSync("HMI reset detected");
    }
  }
#endif
}

void Hmi::loop(uint32_t now) {
  parseRx(now);

  if (state_ == State::BootSync) {
    if (now - lastBootSend_ >= HMI_BOOT_RESEND_MS || lastBootSend_ == 0) {
      lastBootSend_ = now ? now : 1;
      sendBootDefaults();
    }
    if (readyAt_ && now - readyAt_ >= HMI_READY_SETTLE_MS) goLive(now, "RDY handshake");
    else if (now - stateSince_ >= HMI_BOOT_TIME_MS)        goLive(now, "boot timer");
    return;
  }

  // ---------------- Live ----------------
  if (now - lastFullTx_ >= HMI_REFRESH_ALL_MS) {
    forceRefresh();
    lastFullTx_ = now;
#if !FEATURE_OIL_LEVEL && HIDE_OIL_WIDGETS_IN_RAI_ONLY
    send("vis n1,0");
    send("vis j0,0");
#endif
  }

  char b[64];
  if (now - lastAngleTx_ >= HMI_ANGLE_UPDATE_MS) {
    bool any = false;
    if (z0_ != sz0_) { snprintf(b, sizeof(b), "z0.val=%d", z0_); if (send(b)) { sz0_ = z0_; any = true; } }
    if (z1_ != sz1_) { snprintf(b, sizeof(b), "z1.val=%d", z1_); if (send(b)) { sz1_ = z1_; any = true; } }
    if (n0_ != sn0_) { snprintf(b, sizeof(b), "n0.val=%d", n0_); if (send(b)) { sn0_ = n0_; any = true; } }
    if (any) lastAngleTx_ = now;
  }

#if FEATURE_OIL_LEVEL
  if (now - lastOilTx_ >= HMI_OIL_UPDATE_MS) {
    bool any = false;
    if (n1_ != sn1_) { snprintf(b, sizeof(b), "n1.val=%d", n1_); if (send(b)) { sn1_ = n1_; any = true; } }
    if (j0_ != sj0_) { snprintf(b, sizeof(b), "j0.val=%d", j0_); if (send(b)) { sj0_ = j0_; any = true; } }
    if (any) lastOilTx_ = now;
  }
#endif

  if (strcmp(text_, stext_) != 0) {
    snprintf(b, sizeof(b), "t0.txt=\"%s\"", text_);
    if (send(b)) strcpy(stext_, text_);
  }
#if T0_USE_COLOURS
  if ((int)colour_ != scolour_) {
    snprintf(b, sizeof(b), "t0.pco=%u", (unsigned)colour_);
    if (send(b)) scolour_ = colour_;
  }
#endif
}
