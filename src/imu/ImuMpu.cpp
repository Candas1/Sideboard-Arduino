// MPU-6050 / MPU-6500 register family (see include/Imu.h)
#include "ImuFamilies.h"

#ifdef IMU_MPU

// Registers (MPU-6000/6050 register map, rev 4.2; same addresses on the chips below)
#define REG_SMPLRT_DIV        0x19
#define REG_CONFIG            0x1A
#define REG_GYRO_CONFIG       0x1B
#define REG_ACCEL_CONFIG      0x1C
#define REG_ACCEL_XOUT_H      0x3B  // 14 bytes: accel X/Y/Z, temperature, gyro X/Y/Z (big endian)
#define REG_SIGNAL_PATH_RESET 0x68
#define REG_PWR_MGMT_1        0x6B

#define WHO_AM_I_MPU6050      0x68
// MPU-6500 family chips with the same registers for what this driver uses
// (only the temperature formula differs, see mpuRead()):
#define WHO_AM_I_MPU6052C     0x72
#define WHO_AM_I_ICM20689     0x98  // often marked "MPU6050A" on sideboards

#define PWR_MGMT_1_RESET      0x80  // DEVICE_RESET bit, cleared by the chip when the reset is done
#define PWR_MGMT_1_CLK_GYRO_X 0x01  // clock from the gyro X PLL, not sleeping
#define GYRO_FS_500DPS        0x08  // FS_SEL = 1
#define ACCEL_FS_2G           0x00  // AFS_SEL = 0
#define DLPF_260HZ            0x00  // DLPF_CFG = 0

const char *mpuChipName(uint8_t whoAmI){
  switch (whoAmI){
    case WHO_AM_I_MPU6050:  return "MPU6050";
    case WHO_AM_I_MPU6052C: return "MPU6052C";
    case WHO_AM_I_ICM20689: return "ICM-20689";
    default:                return nullptr;
  }
}

// Same setup as the Adafruit MPU6050 library used before: reset, divider 0,
// DLPF 260 Hz, ±500 °/s, ±2 g, clock from the gyro X PLL
bool mpuBegin(ImuBus &bus){
  // Reset, and wait until the chip clears the reset bit
  if (!bus.writeRegister(REG_PWR_MGMT_1, PWR_MGMT_1_RESET)) return false;
  uint8_t power = PWR_MGMT_1_RESET;
  for (int ms = 0; (power & PWR_MGMT_1_RESET) && ms < 100; ms++){
    delay(1);
    if (!bus.readRegisters(REG_PWR_MGMT_1, &power, 1)) return false;
  }
  if (power & PWR_MGMT_1_RESET) return false;       // reset never finished
  delay(100);
  bus.writeRegister(REG_SIGNAL_PATH_RESET, 0x07);   // reset gyro, accel and temperature signal paths
  delay(100);

  bool ok = bus.writeRegister(REG_SMPLRT_DIV, 0)
         && bus.writeRegister(REG_CONFIG, DLPF_260HZ)
         && bus.writeRegister(REG_GYRO_CONFIG, GYRO_FS_500DPS)
         && bus.writeRegister(REG_ACCEL_CONFIG, ACCEL_FS_2G)
         && bus.writeRegister(REG_PWR_MGMT_1, PWR_MGMT_1_CLK_GYRO_X);
  delay(100);
  return ok;
}

bool mpuRead(ImuBus &bus, uint8_t whoAmI, ImuSample &sample){
  uint8_t b[14];
  if (!bus.readRegisters(REG_ACCEL_XOUT_H, b, sizeof(b))) return false;

  int16_t accel[3] = { imuInt16(&b[0]), imuInt16(&b[2]),  imuInt16(&b[4])  };
  int16_t t        =   imuInt16(&b[6]);
  int16_t gyro[3]  = { imuInt16(&b[8]), imuInt16(&b[10]), imuInt16(&b[12]) };
  imuScale(sample, accel, gyro);

  if (whoAmI == WHO_AM_I_MPU6050){
    sample.temp = t / 340.0f + 36.53f;              // MPU6050 datasheet formula [°C]
  }else{
    // MPU-6500 family formula, as in the FastIMU library for the MPU6500 and the
    // ICM-20689. For the MPU6052C (no datasheet at hand) the MPU6050 formula gave
    // ~34 °C on a board at room temperature, this one ~19 °C.
    sample.temp = (t - 21.0f) / 333.87f + 21.0f;
  }
  return true;
}

#endif // IMU_MPU
