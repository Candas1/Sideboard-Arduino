#include "Imu.h"
#include "ImuFamilies.h"

#if defined(IMU_MPU) || defined(IMU_ICM20X48)

bool Imu::begin(TwoWire &wire){
  wire.begin();
  _bus.wire = &wire;

  for (uint8_t address = 0x68; address <= 0x69; address++){   // AD0 pin low / high
    _bus.address = address;
    uint8_t id;

    #ifdef IMU_MPU
      if (_bus.readRegisters(IMU_MPU_REG_WHO_AM_I, &id, 1) && mpuChipName(id) != nullptr){
        _family = FAMILY_MPU;
        _whoAmI = id;
        _name = mpuChipName(id);
        return mpuBegin(_bus);
      }
    #endif

    #ifdef IMU_ICM20X48
      // Bank 0 is selected after power-up, and the driver leaves bank 0 selected
      if (_bus.readRegisters(IMU_ICM20X48_REG_WHO_AM_I, &id, 1) && icm20x48ChipName(id) != nullptr){
        _family = FAMILY_ICM20X48;
        _whoAmI = id;
        _name = icm20x48ChipName(id);
        return icm20x48Begin(_bus);
      }
    #endif
  }
  return false;
}

bool Imu::read(ImuSample &sample){
  switch (_family){
    #ifdef IMU_MPU
      case FAMILY_MPU:      return mpuRead(_bus, _whoAmI, sample);
    #endif
    #ifdef IMU_ICM20X48
      case FAMILY_ICM20X48: return icm20x48Read(_bus, sample);
    #endif
    default:              return false;
  }
}

const char *Imu::name(){ return _name; }

uint8_t Imu::address(){ return _family == FAMILY_NONE ? 0 : _bus.address; }

// ########################## shared ##########################

bool ImuBus::writeRegister(uint8_t reg, uint8_t value){
  wire->beginTransmission(address);
  wire->write(reg);
  wire->write(value);
  return wire->endTransmission() == 0;
}

bool ImuBus::readRegisters(uint8_t reg, uint8_t *buffer, uint8_t length){
  wire->beginTransmission(address);
  wire->write(reg);
  if (wire->endTransmission() != 0) return false;            // with STOP: no repeated start (see Imu.h)
  if (wire->requestFrom(address, length) != length) return false;
  for (uint8_t i = 0; i < length; i++){
    if (!wire->available()) return false;
    buffer[i] = wire->read();
  }
  return true;
}

void imuScale(ImuSample &sample, const int16_t accel[3], const int16_t gyro[3]){
  const float accelScale = 9.80665f / IMU_ACCEL_LSB_PER_G;      // raw -> m/s²
  const float gyroScale  = 0.017453293f / IMU_GYRO_LSB_PER_DPS; // raw -> rad/s
  sample.ax = accel[0] * accelScale;
  sample.ay = accel[1] * accelScale;
  sample.az = accel[2] * accelScale;
  sample.gx = gyro[0] * gyroScale;
  sample.gy = gyro[1] * gyroScale;
  sample.gz = gyro[2] * gyroScale;
}

#endif // IMU_MPU || IMU_ICM20X48
