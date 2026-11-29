// ICM-20x48 register family (see include/Imu.h).
// Register addresses and bit positions from the Adafruit ICM20X library
// (Adafruit_ICM20X.h / .cpp), which was used before for the ICM-20948.
#include "ImuFamilies.h"

#ifdef IMU_ICM20X48

// Registers are split in 4 banks, selected with REG_BANK_SEL (same address in every bank)
#define REG_BANK_SEL          0x7F  // bank number in bits 5:4
#define B0_PWR_MGMT_1         0x06
#define B0_ACCEL_XOUT_H       0x2D  // 14 bytes: accel X/Y/Z, gyro X/Y/Z, temperature (big endian)
#define B2_GYRO_CONFIG_1      0x01  // full scale in bits 2:1
#define B2_ACCEL_CONFIG       0x14  // full scale in bits 2:1

#define WHO_AM_I_ICM20618     0xA0  // marked "IC2618"; measured, no datasheet at hand
#define WHO_AM_I_ICM20948     0xEA  // Adafruit ICM20948_CHIP_ID

#define PWR_MGMT_1_RESET      0x80  // DEVICE_RESET bit, cleared by the chip when the reset is done
#define PWR_MGMT_1_CLK_AUTO   0x01  // SLEEP bit (6) cleared, clock auto-selected
#define FS_MASK               0x06  // bits 2:1
#define GYRO_FS_500DPS        0x02  // GYRO_FS_SEL = 1
#define ACCEL_FS_2G           0x00  // ACCEL_FS_SEL = 0

const char *icm20x48ChipName(uint8_t whoAmI){
  switch (whoAmI){
    case WHO_AM_I_ICM20618: return "ICM-20618";
    case WHO_AM_I_ICM20948: return "ICM-20948";
    default:                return nullptr;
  }
}

static bool selectBank(ImuBus &bus, uint8_t bank){
  return bus.writeRegister(REG_BANK_SEL, bank << 4);
}

// Change only the full-scale bits, keep the filter settings of the register
static bool setFullScale(ImuBus &bus, uint8_t reg, uint8_t fullScale){
  uint8_t value;
  if (!bus.readRegisters(reg, &value, 1)) return false;
  return bus.writeRegister(reg, (value & ~FS_MASK) | fullScale);
}

// Same sequence as the Adafruit library (reset, wake up, ranges), with the
// ranges of the MPU family. Sample rate dividers stay at their reset value (0).
bool icm20x48Begin(ImuBus &bus){
  if (!selectBank(bus, 0)) return false;

  // Reset, and wait until the chip clears the reset bit
  if (!bus.writeRegister(B0_PWR_MGMT_1, PWR_MGMT_1_RESET)) return false;
  delay(20);
  uint8_t power = PWR_MGMT_1_RESET;
  for (int ms = 0; (power & PWR_MGMT_1_RESET) && ms < 100; ms += 10){
    if (!bus.readRegisters(B0_PWR_MGMT_1, &power, 1)) return false;
    if (power & PWR_MGMT_1_RESET) delay(10);
  }
  if (power & PWR_MGMT_1_RESET) return false;       // reset never finished
  delay(50);

  bool ok = bus.writeRegister(B0_PWR_MGMT_1, PWR_MGMT_1_CLK_AUTO)   // the chip sleeps after reset
         && selectBank(bus, 2)
         && setFullScale(bus, B2_GYRO_CONFIG_1, GYRO_FS_500DPS)
         && setFullScale(bus, B2_ACCEL_CONFIG, ACCEL_FS_2G);
  ok = selectBank(bus, 0) && ok;                    // always leave bank 0 selected (data, WHO_AM_I)
  delay(20);
  return ok;
}

bool icm20x48Read(ImuBus &bus, ImuSample &sample){
  uint8_t b[14];
  if (!bus.readRegisters(B0_ACCEL_XOUT_H, b, sizeof(b))) return false;

  int16_t accel[3] = { imuInt16(&b[0]), imuInt16(&b[2]),  imuInt16(&b[4])  };
  int16_t gyro[3]  = { imuInt16(&b[6]), imuInt16(&b[8]),  imuInt16(&b[10]) };
  int16_t t        =   imuInt16(&b[12]);
  imuScale(sample, accel, gyro);
  sample.temp = t / 333.87f + 21.0f;                // Adafruit ICM20X formula [°C]
  return true;
}

#endif // IMU_ICM20X48
