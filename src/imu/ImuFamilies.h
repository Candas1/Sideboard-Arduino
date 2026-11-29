#ifndef ImuFamilies_h
#define ImuFamilies_h

// Internal to the IMU driver (see include/Imu.h). One source file per register family.
// Each family provides:
//   ...ChipName(whoAmI)  chip name for a WHO_AM_I value, nullptr if not this family
//   ...Begin(bus)        reset and set ±2 g / ±500 °/s
//   ...Read(bus, ...)    one sample in m/s², rad/s and °C

#include "Imu.h"

// Same scale for every chip (see the ranges above)
#define IMU_ACCEL_LSB_PER_G   16384.0f   // ±2 g
#define IMU_GYRO_LSB_PER_DPS  65.5f      // ±500 °/s

// Raw accelerometer and gyroscope values -> m/s² and rad/s
void imuScale(ImuSample &sample, const int16_t accel[3], const int16_t gyro[3]);

// Big-endian 16-bit value from two bytes
static inline int16_t imuInt16(const uint8_t *b){ return (int16_t)(b[0] << 8 | b[1]); }

#ifdef IMU_MPU
  #define IMU_MPU_REG_WHO_AM_I        0x75
  const char *mpuChipName(uint8_t whoAmI);
  bool mpuBegin(ImuBus &bus);
  bool mpuRead(ImuBus &bus, uint8_t whoAmI, ImuSample &sample);
#endif

#ifdef IMU_ICM20X48
  #define IMU_ICM20X48_REG_WHO_AM_I   0x00   // bank 0
  const char *icm20x48ChipName(uint8_t whoAmI);
  bool icm20x48Begin(ImuBus &bus);
  bool icm20x48Read(ImuBus &bus, ImuSample &sample);
#endif

#endif
