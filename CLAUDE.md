# diesel-heater

ESP Diesel Heater: ESP32 controller for a diesel (parking) heater.

- **Toolchain:** PlatformIO + Arduino-ESP32 core 3.x, project in `firmware/` (env `supermini`, board `esp32-c3-devkitm-1`, USB console on the native USB-C, port COM3 on the dev PC)
- **Board:** ESP32-C3 Super Mini (+ AHT10 temp/RH sensor, BSS138 4-ch level shifter) — target: Vevor heater, 3-wire "blue wire" controller bus, Home Assistant over Wi-Fi
- **Wiring:** `hardware/wiring.md` + `hardware/schematic.svg` (variant A: mains USB-C power) and `hardware/schematic-12v.svg` (variant B: from heater RED 12 V). Pins live only in `firmware/include/pins.h`.

## Layout

- `firmware/` — PlatformIO project (`pio run`, `pio run -t upload`, `pio device monitor`); Wi-Fi in `include/secrets.h` (git-ignored, copy from `secrets.example.h`)
- `hardware/` — schematics, PCB, datasheets
- `docs/` — notes, decisions, measurements
