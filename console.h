#pragma once
// =====================================================================
//  console.h  -  serial console for humans AND the web configurator
//
//  Human (Arduino Serial Monitor), one letter:
//    s = status   g = gyro plot   a = accel plot   o = angle plot
//    c = calibrate gyro   y = reset yaw   r = reset stats   q = quiet
//
//  Machine (configurator), lines starting with '$':
//    $hello              -> #{"t":"hello",...}      (also goes quiet)
//    $params             -> one #{"t":"param",...} per setting, then params_end
//    $set <key> <value>  -> #{"t":"pv","k":..,"v":..}
//    $save | $defaults | $cal | $yaw | $reset | $reboot
//    $acal start | cap | done | cancel | clear | state   (accel 6-position)
//    $stream <hz>        -> #{"t":"tel",...} at <hz>, #{"t":"st",...} at 2 Hz
//  Every machine reply starts with '#' followed by one JSON object.
// =====================================================================

namespace Console {
  void begin();
  void poll();   // call from loop()
}
