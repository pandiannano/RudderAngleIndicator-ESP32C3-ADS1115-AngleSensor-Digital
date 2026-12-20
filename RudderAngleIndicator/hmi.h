// =============================================================================
//  hmi.h  -  TJC X2 series HMI (TJC8048X243_011N_I) over UART1
//
//  Every instruction is ASCII terminated by 0xFF 0xFF 0xFF, e.g.
//     z0.val=270ÿÿÿ   n0.val=-45ÿÿÿ   t0.txt="SYSTEM OK"ÿÿÿ   j0.val=58ÿÿÿ   beep 1000ÿÿÿ
//
//  Controls used on the HMI page:
//     z0  pointer   rudder angle meter
//     z1  pointer   rudder on the boat graphic
//     n0  number    rudder angle (deg, signed)
//     n1  number    hydraulic oil level        (Option 2 only)
//     j0  progress  hydraulic oil tank level   (Option 2 only)
//     t0  text      warnings / alarms
// =============================================================================
#pragma once
#include <Arduino.h>
#include "config.h"

class Hmi {
 public:
  enum class State : uint8_t { BootSync, Live };

  void begin();
  void loop(uint32_t now);

  // Restart the start-up synchronisation (defaults for HMI_BOOT_TIME_MS)
  void restartSync(const char* reason);

  // Values the application wants on screen (sent when Live)
  void setRudder(int z0, int z1, int n0);
  void setOil(int n1, int j0);
  void setText(const char* text, uint16_t colour);
  void forceRefresh();            // re-send everything on the next loop

  // Value of z0/z1 to show during start-up (pointer for rudder 0)
  void setBootPointer(int val) { bootPointer_ = val; }

  // Sound the built-in buzzer once (ms). Ignored while not Live.
  void beep(uint32_t ms);

  State state() const { return state_; }
  bool live() const { return state_ == State::Live; }
  uint32_t msInState(uint32_t now) const { return now - stateSince_; }
  const char* lastEvent() const { return lastEvent_; }
  uint32_t txBytes() const { return txBytes_; }

 private:
  bool send(const char* cmd);          // appends FF FF FF; false if TX buffer full
  void sendBootDefaults();
  void parseRx(uint32_t now);
  void onFrame(const uint8_t* f, size_t n, uint32_t now);
  void goLive(uint32_t now, const char* why);

  State state_ = State::BootSync;
  uint32_t stateSince_ = 0;
  uint32_t lastBootSend_ = 0;
  uint32_t readyAt_ = 0;               // 0 = no ready handshake seen
  int bootPointer_ = 0;

  // desired values
  int z0_ = 0, z1_ = 0, n0_ = 0, n1_ = 0, j0_ = 0;
  char text_[48] = "";
  uint16_t colour_ = 0;

  // last sent values (INT32_MIN = never sent)
  int sz0_, sz1_, sn0_, sn1_, sj0_;
  char stext_[48];
  int scolour_;

  uint32_t lastAngleTx_ = 0, lastOilTx_ = 0, lastFullTx_ = 0;

  uint8_t rx_[32];
  size_t rxLen_ = 0;
  uint8_t ffCount_ = 0;

  char lastEvent_[40] = "none";
  uint32_t txBytes_ = 0;
};

extern Hmi g_hmi;
