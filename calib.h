#pragma once
// =====================================================================
//  calib.h  -  sensor calibration: storage in flash + accel 6-position
//
//  Gyro bias : measured at every boot (quad still), saved to flash so the
//              next boot can start from it even if the quad is moving.
//  Accel     : 6-position calibration. Place the quad on each of its six
//              sides; the firmware finds an offset and scale per axis so
//              that the accel reads exactly 1 g in every direction.
//
//  NOTE: flash writes pause both CPU cores for a few ms. Fine on the
//  bench; once arming exists these must be refused while armed.
// =====================================================================
#include <Arduino.h>

namespace Calib {
  void begin();   // after Imu::begin(): load saved calibration into the IMU
  void poll();    // from loop(): saves a new gyro bias when it changes

  // ---- accel 6-position session ----
  // Faces, named by how the QUAD sits (body frame):
  //   0 level (top up)   1 upside down     2 nose up
  //   3 nose down        4 right side down 5 left side down
  constexpr int N_FACES = 6;
  const char *faceName(int face);

  void    accStart();                  // begin a new session
  void    accCancel();
  bool    accActive();
  uint8_t accMask();                   // bit per captured face
  bool    accCapture();                // start a 0.5 s capture; false if busy / no session

  // Poll while a capture runs. Returns:
  //   0 = still running / nothing to report   1 = captured (face set)
  //   2 = quad moved, try again               3 = not lying flat on a side
  int     accCapturePoll(int &face);

  // Fit, check, apply and save. On failure returns false and fills msg.
  bool    accFinish(char *msg, size_t msgLen, float &worstErr);
  void    accClear();                  // remove accel calibration
  bool    accCalibrated();
}
