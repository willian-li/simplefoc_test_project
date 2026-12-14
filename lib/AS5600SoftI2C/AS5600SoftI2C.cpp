#include "AS5600SoftI2C.h"

void AS5600SoftI2C::latchFault() {
  if (!fault_) {
    fault_ = true;
    if (on_fault_) on_fault_();
  }
}

bool AS5600SoftI2C::readRegister(uint8_t reg, uint8_t* data, uint16_t length) {
  if (fault_) return false;
  const uint32_t start = micros();
  status_ = I2C_RegisterRead(0x36, reg, data, length);
  if (reg == 0x0E) read_us_ = (uint32_t)(micros() - start);
  if (status_ != I2C_STATUS_OK) {
    ++errors_;
    latchFault();
    return false;
  }
  return true;
}

bool AS5600SoftI2C::refreshMagnetStatus() {
  uint8_t value;
  if (!readRegister(0x0B, &value, 1)) return false;
  magnet_ = value;
  // MD must be set, ML/MH must be clear.
  if (!(magnet_ & 0x20) || (magnet_ & 0x18)) {
    latchFault();
    return false;
  }
  return true;
}

bool AS5600SoftI2C::begin(void (*onFault)()) {
  if (fault_) return false; // Fault recovery requires reboot and recalibration.
  on_fault_ = onFault;
  SoftI2C_Init();
  if (!refreshMagnetStatus()) return false;
  const float angle = getSensorAngle();
  if (fault_) return false;
  // Initialise from one valid transaction; never publish failed samples.
  angle_prev = vel_angle_prev = angle;
  angle_prev_ts = vel_angle_prev_ts = micros();
  full_rotations = vel_full_rotations = 0;
  velocity = 0;
  return true;
}

float AS5600SoftI2C::getSensorAngle() {
  uint8_t bytes[2];
  // ANGLE high byte (0x0E), then low byte (0x0F), one transaction.
  if (!readRegister(0x0E, bytes, 2)) return -1.0f;
  raw_ = ((uint16_t(bytes[0]) << 8) | bytes[1]) & 0x0FFF;
  return float(raw_) * (_2PI / 4096.0f);
}
