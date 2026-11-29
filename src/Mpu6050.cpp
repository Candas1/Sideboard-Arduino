#ifdef MPU6050

#include "Mpu6050.h"

// Registers (MPU-6000/6050 register map, rev 4.2)
#define REG_SMPLRT_DIV        0x19
#define REG_CONFIG            0x1A
#define REG_GYRO_CONFIG       0x1B
#define REG_ACCEL_CONFIG      0x1C
#define REG_ACCEL_XOUT_H      0x3B  // 14 bytes: accel X/Y/Z, temperature, gyro X/Y/Z (big endian)
#define REG_SIGNAL_PATH_RESET 0x68
#define REG_PWR_MGMT_1        0x6B
#define REG_WHO_AM_I          0x75

#define WHO_AM_I_MPU6050      0x68
// Chips of the MPU-6500 family with the same registers for what this driver uses
// (only the temperature formula differs, see read()):
#define WHO_AM_I_MPU6052C     0x72
#define WHO_AM_I_ICM20689     0x98  // often marked "MPU6050A" on sideboards
#define PWR_MGMT_1_RESET      0x80  // DEVICE_RESET bit, cleared by the chip when the reset is done
#define PWR_MGMT_1_CLK_GYRO_X 0x01  // clock from the gyro X PLL, not sleeping

#define GYRO_FS_500DPS        0x08  // FS_SEL = 1
#define ACCEL_FS_2G           0x00  // AFS_SEL = 0
#define DLPF_260HZ            0x00  // DLPF_CFG = 0

// Scale factors for the ranges above (datasheet, sensitivity)
#define ACCEL_LSB_PER_G       16384.0f
#define GYRO_LSB_PER_DPS      65.5f
#define GRAVITY               9.80665f      // [m/s²]
#define DEG_TO_RAD_F          0.017453293f

bool Mpu6050::begin(TwoWire &wire, uint8_t address){
  _wire = &wire;
  _address = address;
  _wire->begin();

  if (!readRegisters(REG_WHO_AM_I, &_whoAmI, 1)) return false;
  if (_whoAmI != WHO_AM_I_MPU6050 && _whoAmI != WHO_AM_I_MPU6052C && _whoAmI != WHO_AM_I_ICM20689) return false;

  // Reset, and wait until the chip clears the reset bit
  if (!writeRegister(REG_PWR_MGMT_1, PWR_MGMT_1_RESET)) return false;
  uint8_t power = PWR_MGMT_1_RESET;
  for (int ms = 0; (power & PWR_MGMT_1_RESET) && ms < 100; ms++){
    delay(1);
    if (!readRegisters(REG_PWR_MGMT_1, &power, 1)) return false;
  }
  if (power & PWR_MGMT_1_RESET) return false;       // reset never finished
  delay(100);
  writeRegister(REG_SIGNAL_PATH_RESET, 0x07);   // reset gyro, accel and temperature signal paths
  delay(100);

  bool ok = writeRegister(REG_SMPLRT_DIV, 0)
         && writeRegister(REG_CONFIG, DLPF_260HZ)
         && writeRegister(REG_GYRO_CONFIG, GYRO_FS_500DPS)
         && writeRegister(REG_ACCEL_CONFIG, ACCEL_FS_2G)
         && writeRegister(REG_PWR_MGMT_1, PWR_MGMT_1_CLK_GYRO_X);
  delay(100);
  return ok;
}

bool Mpu6050::read(ImuSample &sample){
  uint8_t b[14];
  if (!readRegisters(REG_ACCEL_XOUT_H, b, sizeof(b))) return false;

  int16_t ax = (int16_t)(b[0]  << 8 | b[1]);
  int16_t ay = (int16_t)(b[2]  << 8 | b[3]);
  int16_t az = (int16_t)(b[4]  << 8 | b[5]);
  int16_t t  = (int16_t)(b[6]  << 8 | b[7]);
  int16_t gx = (int16_t)(b[8]  << 8 | b[9]);
  int16_t gy = (int16_t)(b[10] << 8 | b[11]);
  int16_t gz = (int16_t)(b[12] << 8 | b[13]);

  const float accelScale = GRAVITY / ACCEL_LSB_PER_G;          // raw -> m/s²
  const float gyroScale  = DEG_TO_RAD_F / GYRO_LSB_PER_DPS;    // raw -> rad/s
  sample.ax = ax * accelScale;
  sample.ay = ay * accelScale;
  sample.az = az * accelScale;
  sample.gx = gx * gyroScale;
  sample.gy = gy * gyroScale;
  sample.gz = gz * gyroScale;
  if (_whoAmI == WHO_AM_I_MPU6050){
    sample.temp = t / 340.0f + 36.53f;                         // MPU6050 datasheet formula [°C]
  }else{
    // MPU-6500 family formula, as in the FastIMU library for the MPU6500 and the
    // ICM-20689. For the MPU6052C (no datasheet at hand) the MPU6050 formula gave
    // ~34 °C on a board at room temperature, this one ~19 °C.
    sample.temp = (t - 21.0f) / 333.87f + 21.0f;
  }
  return true;
}

bool Mpu6050::writeRegister(uint8_t reg, uint8_t value){
  _wire->beginTransmission(_address);
  _wire->write(reg);
  _wire->write(value);
  return _wire->endTransmission() == 0;
}

bool Mpu6050::readRegisters(uint8_t reg, uint8_t *buffer, uint8_t length){
  _wire->beginTransmission(_address);
  _wire->write(reg);
  if (_wire->endTransmission() != 0) return false;            // with STOP: no repeated start (see Mpu6050.h)
  if (_wire->requestFrom(_address, length) != length) return false;
  for (uint8_t i = 0; i < length; i++){
    if (!_wire->available()) return false;
    buffer[i] = _wire->read();
  }
  return true;
}

#endif // MPU6050
