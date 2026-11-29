#ifndef Mpu6050_h
#define Mpu6050_h

#include <Arduino.h>
#include <Wire.h>
#include "ImuSample.h"

// Minimal MPU6050 driver: raw register access over I2C, no DMP.
// Every register read is "write the register address + STOP, then read",
// without a repeated start: the GD32 Wire library does not handle
// endTransmission(false) (the bus stays busy and the read returns nothing).
//
// Same setup as the Adafruit MPU6050 library used before:
// accelerometer ±2 g, gyroscope ±500 °/s, digital low-pass filter 260 Hz,
// sample rate divider 0, clock from the gyro X PLL.
class Mpu6050{
  public:
    bool begin(TwoWire &wire = Wire, uint8_t address = 0x68);  // false if WHO_AM_I is not 0x68 (MPU6050), 0x72 (MPU6052C) or 0x98 (ICM-20689)
    bool read(ImuSample &sample);                             // false if the I2C read failed

  private:
    bool writeRegister(uint8_t reg, uint8_t value);
    bool readRegisters(uint8_t reg, uint8_t *buffer, uint8_t length);

    TwoWire *_wire = nullptr;
    uint8_t _address = 0x68;
    uint8_t _whoAmI = 0;
};

#endif
