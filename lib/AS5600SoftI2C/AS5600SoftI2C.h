#pragma once
#include <SimpleFOC.h>
#include "bus.h"

class AS5600SoftI2C : public Sensor {
 public:
  bool begin(void (*onFault)());
  bool refreshMagnetStatus();
  bool faulted() const { return fault_; }
  uint16_t rawAngle() const { return raw_; }
  uint8_t magnetStatus() const { return magnet_; }
  I2C_Status lastStatus() const { return status_; }
  uint32_t errorCount() const { return errors_; }
  uint32_t readTimeUs() const { return read_us_; }
 protected:
  float getSensorAngle() override;
 private:
  bool readRegister(uint8_t reg, uint8_t* data, uint16_t length);
  void latchFault();
  void (*on_fault_)() = nullptr;
  uint16_t raw_ = 0;
  uint8_t magnet_ = 0;
  I2C_Status status_ = I2C_STATUS_NOT_INITIALIZED;
  uint32_t errors_ = 0, read_us_ = 0;
  bool fault_ = false;
};
