#include "aht10.h"

#include <Arduino.h>

// Works with genuine AHT10 (init 0xE1) and with the AHT20-type chips found on
// many modules sold as "AHT10" (init 0xBE, status 0x18, 7-byte reply with CRC).
// These chips NACK reads while a measurement is running, so reads are retried.

namespace {
constexpr uint8_t CMD_SOFT_RESET = 0xBA;
constexpr uint8_t CMD_INIT_AHT10 = 0xE1;
constexpr uint8_t CMD_INIT_AHT20 = 0xBE;
constexpr uint8_t CMD_MEASURE = 0xAC;
constexpr uint8_t STATUS_BUSY = 0x80;
constexpr uint8_t STATUS_CALIBRATED = 0x08;
}  // namespace

bool Aht10::command(uint8_t c, uint8_t a, uint8_t b, bool withArgs) {
  wire_.beginTransmission(addr_);
  wire_.write(c);
  if (withArgs) {
    wire_.write(a);
    wire_.write(b);
  }
  return wire_.endTransmission() == 0;
}

bool Aht10::readStatus(uint8_t &status) {
  for (int tries = 0; tries < 5; ++tries) {
    if (wire_.requestFrom(addr_, (uint8_t)1) == 1) {
      status = wire_.read();
      return true;
    }
    delay(10);
  }
  return false;
}

bool Aht10::begin() {
  delay(40);  // power-up time
  if (!command(CMD_SOFT_RESET)) return present_ = false;
  delay(20);

  uint8_t status = 0;
  if (!readStatus(status)) return present_ = false;
  present_ = true;
  if (status & STATUS_CALIBRATED) return true;

  // Not calibrated yet: AHT10 init, or AHT20 init if the chip NACKs that.
  if (!command(CMD_INIT_AHT10, 0x08, 0x00, true)) command(CMD_INIT_AHT20, 0x08, 0x00, true);
  delay(10);
  return readStatus(status) && (status & STATUS_CALIBRATED);
}

bool Aht10::read(float &tempC, float &rh) {
  if (!command(CMD_MEASURE, 0x33, 0x00, true)) return false;
  delay(80);

  uint8_t b[6] = {0};
  bool ok = false;
  for (int tries = 0; tries < 10 && !ok; ++tries) {
    if (wire_.requestFrom(addr_, (uint8_t)6) == 6) {
      for (auto &x : b) x = wire_.read();
      ok = !(b[0] & STATUS_BUSY);
    }
    if (!ok) delay(20);
  }
  if (!ok) return false;

  uint32_t rawH = ((uint32_t)b[1] << 12) | ((uint32_t)b[2] << 4) | (b[3] >> 4);
  uint32_t rawT = ((uint32_t)(b[3] & 0x0F) << 16) | ((uint32_t)b[4] << 8) | b[5];
  if (rawH == 0 && rawT == 0) return false;  // no measurement taken
  rh = rawH * 100.0f / 1048576.0f;
  tempC = rawT * 200.0f / 1048576.0f - 50.0f;
  return true;
}
