// Minimal AHT10 driver (I2C 0x38). Blocking read, ~80 ms per measurement.
#pragma once
#include <Wire.h>

class Aht10 {
 public:
  explicit Aht10(TwoWire &wire, uint8_t addr = 0x38) : wire_(wire), addr_(addr) {}

  // Soft reset + calibration. Returns false if the sensor does not answer.
  bool begin();

  // One measurement. Returns false on I2C error or timeout.
  bool read(float &tempC, float &rh);

  bool present() const { return present_; }

 private:
  bool command(uint8_t c, uint8_t a = 0, uint8_t b = 0, bool withArgs = false);
  bool readStatus(uint8_t &status);
  TwoWire &wire_;
  uint8_t addr_;
  bool present_ = false;
};
