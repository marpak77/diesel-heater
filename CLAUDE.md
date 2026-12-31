# diesel-heater

ESP Diesel Heater: ESP32 controller for a diesel (parking) heater.

- **Toolchain:** PlatformIO + Arduino-ESP32 core 3.x, project in `firmware/` (env `supermini`, board `esp32-c3-devkitm-1`, USB console on the native USB-C, port COM3 on the dev PC)
- **Board:** ESP32-C3 Super Mini (+ AHT10 temp/RH sensor, BSS138 4-ch level shifter) — target: Vevor heater, 3-wire controller bus (pulse-length code, see `docs/protocol.md`), Home Assistant over Wi-Fi
- **Wiring:** `hardware/wiring.md` + `hardware/schematic.svg` (variant A: mains USB-C power) and `hardware/schematic-12v.svg` (variant B: from heater RED 12 V; **not used**, RED measures 5 V on this heater). Pins live only in `firmware/include/pins.h`.

## Layout

- `firmware/` — PlatformIO project; Wi-Fi and MQTT login in `include/secrets.h` (git-ignored, copy from `secrets.example.h`)
  - On this PC, Windows Smart App Control blocks `pio.exe`, so run PlatformIO as a module: `%USERPROFILE%\.platformio\penv\Scripts\python.exe -m platformio run` (also `-t upload --upload-port COM3`).
  - Over Wi-Fi (no USB): build, then `python tools/ota_upload.py` (posts `.pio/build/supermini/firmware.bin` to `http://<OTA_HOST>/update`, login = MQTT user from secrets.h).
  - `tools/analyze_bus.py` analyses bus captures (CSV from `/frames.csv` or the JSON-lines log from MQTT).
- `hardware/` — schematics, PCB, datasheets
- `docs/` — notes, decisions, measurements; `docs/protocol-capture.md` = how to capture and verify the heater protocol

## Running device

- ESP at `diesel-heater.local` (DHCP with a router reservation; real IP and MAC in the git-ignored `CLAUDE.local.md`. Do not set `STATIC_IP` to an address inside the DHCP pool: suspected cause of IP conflicts; status page, `/heater` decoded heater state, `/frames`, `/frames.csv`, `/edges` pulse timing, `/update`), node id `diesel_heater_d264`. The heater bus is a pulse-length code, not UART: see `docs/protocol.md`.
- MQTT (Mosquitto on Home Assistant): `diesel_heater_d264/state` (sensors), `/heater` (decoded heater state, retained, on change + every 60 s; see `docs/phase2-control.md`), `/status` (online/offline), `/bus` (markers, commands, changed replies and one full cycle a minute; the ESP's own `/frames` keeps everything), `/cmd` (`mark <text>`, `mode pulse|uart`, `mqtt changes|valid|all`, `detect`, `baud <n>`, `clear`; heater control: `control on|off`, `power on|off`, `level <n>|up|down`, `fan on|off`, `poll pause <s>`, `send <hex>`; `wifi test <s>` simulates an outage), `/heater/{power,level,fan,control}/set` (HA command entities). Control (firmware 0.10) is off by default and only transmits with the panel gone and JP1 fitted: see `docs/phase2-control.md`.
- Permanent bus log: Home Assistant appends every `/bus` message to `\\HOMEASSISTANT\share\diesel_heater\bus-YYYY-MM-DD.jsonl` (Samba; use the host name, not the IP: Windows keeps the login per server name). Analyse with `tools/analyze_bus.py <file>`.
- Home Assistant itself is handled by the separate "Home Assistant" Claude session.
