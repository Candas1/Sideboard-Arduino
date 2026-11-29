#ifndef Imu_h
#define Imu_h

#include <Arduino.h>
#include <Wire.h>
#include "ImuSample.h"

// IMU driver: finds the chip from its WHO_AM_I register, then reads raw
// registers over I2C (no DMP, no vendor library).
//
// Register families, enabled with build flags (see platformio.ini [features]):
//   IMU_MPU        MPU-6050 / MPU-6500 map, WHO_AM_I at 0x75:
//                  MPU6050 (0x68), MPU6052C (0x72), ICM-20689 (0x98, marked "MPU6050A")
//   IMU_ICM20X48   ICM-20x48 map (register banks), WHO_AM_I at 0x00:
//                  ICM-20618 (0xA0, marked "IC2618"), ICM-20948 (0xEA)
// Every chip is set to ±2 g and ±500 °/s, so the samples are comparable.
//
// Register reads are "write the register address + STOP, then read", without
// a repeated start: the GD32 Wire library does not handle endTransmission(false).

class ImuBus{
  public:
    TwoWire *wire = nullptr;
    uint8_t address = 0;
    bool writeRegister(uint8_t reg, uint8_t value);
    bool readRegisters(uint8_t reg, uint8_t *buffer, uint8_t length);
};

class Imu{
  public:
    bool begin(TwoWire &wire = Wire);  // looks for a known chip at 0x68, then 0x69
    bool read(ImuSample &sample);      // false if no chip or the I2C read failed
    const char *name();                // detected chip, e.g. "MPU6050"; "none" if not found
    uint8_t address();                 // I2C address of the detected chip

  private:
    enum Family { FAMILY_NONE, FAMILY_MPU, FAMILY_ICM20X48 };   // not "MPU": CMSIS macro
    Family _family = FAMILY_NONE;
    uint8_t _whoAmI = 0;
    const char *_name = "none";
    ImuBus _bus;
};

#endif
