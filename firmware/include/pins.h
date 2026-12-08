// Pin map for the ESP32-C3 Super Mini. The only place pins are defined.
// Source of truth for the wiring: hardware/wiring.md and hardware/schematic.svg.
#pragma once

// Heater bus (BLUE wire, through U3 level shifter channel 1)
constexpr int PIN_HTR_RX = 3;  // UART1 RX  <- U3 LV1
constexpr int PIN_HTR_TX = 4;  // UART1 TX  -> JP1 -> D4 -> U3 LV1 (Phase 2 only)

// AHT10 (I2C, address 0x38, powered from 3V3)
constexpr int PIN_I2C_SCL = 6;
constexpr int PIN_I2C_SDA = 7;

// On-board parts (strapping pins, leave free otherwise)
constexpr int PIN_LED  = 8;  // on-board LED, active low
constexpr int PIN_BOOT = 9;  // BOOT button, active low
