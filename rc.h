#pragma once
// =====================================================================
//  rc.h  -  RC receiver input: CRSF over a UART
//
//  Your chain:  FS-CT6B transmitter -> FS-R6B receiver (PWM)
//               -> bridge ESP32 (PWM -> CRSF) -> this board, GPIO16 or 17
//                  (auto-detected, see config.h)
//
//  CRSF frame:  [sync] [len] [type] [payload ...] [crc8]
//    sync  0xC8 (or 0xEE / 0xEA / 0xEC)
//    len   bytes after it: type + payload + crc
//    crc   CRC-8 / DVB-S2 (poly 0xD5) over type + payload
//    type 0x16 = RC channels: 16 x 11-bit values packed in 22 bytes
//    type 0x14 = link statistics (link quality, RSSI), if the sender has it
//
//  Runs in its own low-priority task on core 0, away from the flight loop.
// =====================================================================
#include <Arduino.h>

struct RcState {
  bool     linkUp;        // frames arriving and not stale (see rc_timeout)
  uint32_t frameAgeMs;    // since the last valid channel frame
  uint16_t ch[16];        // raw channels in microseconds (988..2012)
  // Mapped sticks (using rc_map, deadband):
  float roll, pitch, yaw; // -1 .. +1  stick positions: right / forward / right = +
                          // (forward pitch stick = nose DOWN; the controller handles that)
  float throttle;         //  0 .. 1
  // Diagnostics
  uint32_t frames;        // valid channel frames received
  uint32_t crcErrors;     // frames dropped for a bad checksum
  uint16_t frameRateHz;   // measured over the last second
  bool     haveLinkStats; // sender reports link quality
  uint8_t  lq;            // uplink link quality, % (if haveLinkStats)
  int8_t   rssi;          // dBm (if haveLinkStats)
  // Auto-detection
  bool     locked;        // found the bridge: rxPin/baud below are in use
  int8_t   rxPin;         // pin being listened on (or tried right now)
  uint32_t baud;
  // Wiring diagnostics (sampled ~1 kHz, last second)
  uint32_t bytes;         // raw bytes received, any content
  uint8_t  levelA, levelB;      // current level on PIN_RC_A / PIN_RC_B
  uint16_t lowA, lowB;          // samples seen LOW in the last second
                                // (idle UART = HIGH; activity = some LOWs)
};

namespace Rc {
  void    begin();        // start the UART + parser task
  RcState state();        // consistent copy, any task
}
