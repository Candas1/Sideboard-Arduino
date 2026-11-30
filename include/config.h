// Define to prevent recursive inclusion
#ifndef CONFIG_H
#define CONFIG_H


// Features are enabled with build_flags in platformio.ini ([features] section):
//   DEBUG_RTT         SEGGER RTT debug
//   HOVER_SERIAL      Send commands to the mainboard and receive feedback
//   TEST              Send test commands to the mainboard (needs HOVER_SERIAL)
//   REMOTE            433Mhz receiver
//   IMU_MPU, IMU_ICM20X48  IMU register families, chip detected at boot (see Imu.h)
//   AHRS              Pitch/roll from the IMU (complementary filter, see TiltFilter.h)
//   IBUS              FlySky iBUS receiver on USART0/USART1 RX = PA10 (AUX), drives cmd1/cmd2

// Debug output stream. Defined here, not as a build flag, because libraries
// (e.g. Adafruit BusIO) use their own DEBUG_SERIAL macro.
#ifdef DEBUG_RTT
  #define DEBUG_SERIAL rtt
#endif

// Hover serial protocol
#ifdef HOVER_SERIAL
  #define HOVER_SERIAL_BAUD   115200    // [-] Baud rate for HoverSerial (used to communicate with the hoverboard)
#endif

// FlySky iBUS receiver, same channel use as hoverboard-sideboard-hack-GD (CONTROL_IBUS):
//   ch1 -> cmd1, ch2 -> cmd2 (1000..2000 us -> -1000..1000, 0 within IBUS_DEADBAND of 1500)
//   ch7 aux (2 positions), ch8 control type FOC/SIN/COM (3 positions),
//   ch9 control mode VOLTAGE/SPEED/TORQUE (3 positions), ch10 field weakening (2 positions)
// Channels the transmitter does not use read 1000 on a FlySky FS-i6 + FS-iA6B (ch8/ch9 then select FOC / VOLTAGE).
// No frame for IBUS_TIMEOUT (receiver unplugged or unpowered): commands 0 and aux off.
// The FS-iA6B keeps sending frames when the transmitter is off or out of range: the last values,
// or the failsafe values set on the transmitter. Set the failsafe of ch1/ch2 to the middle
// (commands 0) and ch7 to aux off, otherwise the board keeps the last commands.
#ifdef IBUS
  #define IBUS_BAUD           115200    // [bit/s]
  #define IBUS_TIMEOUT        100       // [ms] no valid frame for this long = signal lost (frames every 7 ms)
  #define IBUS_DEADBAND       10        // [us] ch1/ch2 this close to 1500 = command 0 (stick at rest, failsafe)
#endif

// Test
#ifdef TEST
  #define SPEED_MAX_TEST      50        // [-] Maximum speed for testing
  #define SPEED_STEP          2         // [-] Speed step
#endif

#define TIME_SEND           100         // [ms] Sending time interval
#define FEEDBACK_TIMEOUT    600         // [ms] No valid feedback frame for this long = mainboard link lost
#define TIME_IMU            5           // [ms] IMU read / AHRS update interval (fixed rate for the filter)
#define IMU_I2C_CLOCK       400000      // [Hz] I2C clock for the IMU (fast mode; default 100 kHz)
#define TILT_TIME_CONSTANT  0.5f        // [s] AHRS: how fast the accelerometer corrects the gyro drift
#define TILT_BIAS_TIME_CONSTANT 10.0f   // [s] AHRS: how fast the gyro bias is learnt
#define TIME_TELEMETRY      20          // [ms] Telemetry line interval (debug command p, see tools/rtt_monitor.py)

// 433Mhz RF Remote
#ifdef REMOTE 
  #define REMOTE_BUTTON1 6637793        // Switch to FOC control type
  #define REMOTE_BUTTON2 6637794        // Switch to SIN control type
  #define REMOTE_BUTTON3 6637796        // Switch to COM control type
  #define REMOTE_BUTTON4 6637800        // Does nothing for now
#endif 

#if defined(MPU6050) || defined(ICM20948)
  #error "-D MPU6050 / -D ICM20948 were replaced by -D IMU_MPU / -D IMU_ICM20X48 (see platformio.ini)"
#endif

// IMU: any enabled register family; the chip is detected at boot
#if defined(IMU_MPU) || defined(IMU_ICM20X48)
  #define IMU
#endif

#endif //  CONFIG_H
