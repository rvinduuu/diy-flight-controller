#pragma once
// =====================================================================
//  config.h  -  every hardware / tuning constant lives here
// =====================================================================

// ---------------- IMU wiring (MPU6500 / MPU9250 over SPI) ----------------
#define PIN_IMU_SCK     13   // MPU "SCL"
#define PIN_IMU_MOSI    12   // MPU "SDA"
#define PIN_IMU_MISO     9   // MPU "AD0" (SDO)
#define PIN_IMU_CS       3   // MPU "NCS"
#define PIN_IMU_INT     46   // MPU "INT"  (data-ready)
#define PIN_IMU_FSYNC    8   // MPU "FSYNC" (held low, unused)
// Fallback: MPU6050 (I2C only), tried when no SPI IMU answers.
// GPIO13 is shared with the SPI clock, so only one of the two can be fitted.
#define PIN_IMU_I2C_SDA 11
#define PIN_IMU_I2C_SCL 13
#define IMU_I2C_HZ   1000000   // MPU6050 is rated 400 kHz; this one reads cleanly at 1 MHz (245 us / sample)
#define IMU_I2C_SLOW_HZ 400000 // used if 1 MHz fails the register check

// ---------------- Motors (ESC signal, DShot300 later) ----------------
// Betaflight quad-X numbering, seen from above, nose forward:
//   M4 front-left (CW)    M2 front-right (CCW)
//   M3 rear-left  (CCW)   M1 rear-right  (CW)
#define PIN_MOTOR1       4   // rear right
#define PIN_MOTOR2       5   // front right
#define PIN_MOTOR3       6   // rear left
#define PIN_MOTOR4       7   // front left

// ---------------- RC receiver (CRSF from the bridge ESP32) ----------------
// The bridge is wired to GPIO16 + GPIO17. Which one is its TX is found
// automatically: the firmware listens on each (and each baud rate below)
// until a frame with a valid CRC arrives, then locks on. It never
// transmits on these pins, so swapped wires can't cause a TX-vs-TX fight.
#define PIN_RC_A        16
#define PIN_RC_B        17
#define CRSF_BAUD   420000   // standard CRSF rate (what Betaflight expects)
#define RC_PROBE_MS    400   // listen this long per pin/baud before moving on
#define RC_RELOCK_MS  3000   // locked but silent this long -> search again
#define RC_TASK_CORE     0
#define RC_TASK_PRIORITY 5

// ---------------- Defaults for live settings ----------------
// These are only the FIRST-BOOT values. After that, the values saved from
// the configurator (in flash) win. Use "Reset to defaults" to return here.
//
// Body frame used by the whole flight controller ("FRD"):
//   +X = forward (nose)     +roll  rate = right side goes DOWN
//   +Y = right              +pitch rate = nose goes UP
//   +Z = down               +yaw   rate = nose turns RIGHT (clockwise seen from above)
//
// Board orientation (see table in imu.cpp):
//   0 chip up,   X to nose     4 chip down, X to nose
//   1 chip up,   X to right    5 chip down, X to right
//   2 chip up,   X to tail     6 chip down, X to tail
//   3 chip up,   X to left     7 chip down, X to left
// "chip up" = component side facing the sky.
#define DEFAULT_IMU_ORIENT     1      // our mount: chip up, X arrow to the right

#define DEFAULT_GYRO_LPF       1      // 0=184 Hz  1=92 Hz  2=41 Hz  3=20 Hz
#define DEFAULT_ACC_LPF        1      // 0=99 Hz   1=45 Hz  2=21 Hz  3=10 Hz
#define DEFAULT_GYRO_CAL_P2P   3.0f   // deg/s
#define DEFAULT_ATT_KP         0.5f   // Mahony proportional gain
#define DEFAULT_ATT_KI         0.02f  // Mahony integral gain
#define DEFAULT_RC_MAP         0      // 0 = AETR (FlySky order), 1 = TAER
#define DEFAULT_RC_DEADBAND    5      // us around centre treated as centre
#define DEFAULT_RC_TIMEOUT_MS  250    // no frame for this long = signal lost
#define DEFAULT_ARM_CHANNEL    5      // CH5 = arm switch
#define DEFAULT_ARM_THRESHOLD  1800   // us: above = ARM, below (minus 100) = DISARM
#define DEFAULT_MOTOR_IDLE     5.5f   // % throttle while armed
#define DEFAULT_MOTOR_TEST_MAX 20.0f  // % : motor test slider tops out here

// Flight control. Conservative starting values for an F330 with
// 8-10" props; checked in simulation (stable with 2x inertia / slower
// motors). Tune in the configurator's PID tab.
#define DEFAULT_PID_RP_P   1.0f
#define DEFAULT_PID_RP_I   8.0f
#define DEFAULT_PID_RP_D  30.0f
#define DEFAULT_PID_Y_P    3.0f
#define DEFAULT_PID_Y_I    5.0f
#define DEFAULT_PID_Y_D    0.0f
#define DEFAULT_ANGLE_P    4.0f
#define DEFAULT_ANGLE_MAX 30.0f
#define DEFAULT_ANGLE_RATE 200.0f
#define DEFAULT_YAW_RATE  180.0f
#define DEFAULT_THR_MAX   75.0f    // % ; keeps first flights tame
#define DEFAULT_PID_LIMIT  0.30f
#define DEFAULT_I_LIMIT    0.15f
#define DEFAULT_DTERM_LPF 40.0f    // Hz, 2 stages (motor vibration is ~80-200 Hz)

// ---------------- IMU bus ----------------
#define IMU_SPI_WRITE_HZ   1000000   // datasheet: register writes <= 1 MHz
#define IMU_SPI_READ_HZ   10000000   // datasheet: sensor reads up to 20 MHz

// ---------------- Gyro calibration ----------------
#define GYRO_CAL_SAMPLES       1000   // 1 s at 1 kHz

// ---------------- Timing / tasks ----------------
#define IMU_RATE_HZ          1000
#define IMU_TIMEOUT_MS          5    // no data-ready for this long = IMU fault
#define FLIGHT_TASK_CORE        1
#define FLIGHT_TASK_PRIORITY   (configMAX_PRIORITIES - 2)
#define FLIGHT_TASK_STACK    6144

// ---------------- Serial / configurator ----------------
#define SERIAL_BAUD        115200
#define TELEMETRY_HZ_MAX       60
