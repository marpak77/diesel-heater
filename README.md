# ESP Diesel Heater

ESP32-C3 monitor and controller for cheap Chinese diesel parking heaters (Vevor and similar) that come with the **5-button Bluetooth controller**. It connects to the heater's 3-wire controller cable and links the heater to Home Assistant over Wi-Fi (MQTT).

> [!WARNING]
> **Use at your own risk.** This is a hobby project that works with a fuel-burning heater. A mistake in the wiring, firmware or settings can cause **fire, burns, carbon monoxide poisoning, or damage to the heater**. There is no warranty of any kind, and the author accepts no liability for injury, damage or loss. If you are not sure what you are doing, do not build this.

## Safety

- Install a working **carbon monoxide alarm** and a **smoke alarm** near the heater and where people sleep.
- Lead the exhaust outside and check it for leaks.
- **Do not run the heater unattended or while everyone is asleep** under the control of this project.
- Never cut the heater's 12 V supply to stop it. It needs its cool-down run (about 6 minutes).
- Keep a way to stop the heater without the ESP: keep the original controller, so you can plug it back in.
- The failsafes in this firmware are a convenience, not a certified safety system.
- Modifying the heater may void its warranty and break local rules or insurance terms.
- Keep the ESP on your home network only. Its status page has no password, so never open it to the internet.

## Is my heater compatible?

This was developed and tested on **one** Vevor heater. Heaters that look the same can have different electronics inside.

| Check | Expected |
|---|---|
| Controller | 5 buttons, LCD, Bluetooth phone app |
| Cable to the controller | 3 wires: red, black, blue |
| Blue wire when idle | about 5 V (measured against black) |
| Signal on the blue wire | pulse-length code with a 30 ms LOW sync, see [docs/protocol.md](docs/protocol.md) |

It does **not** work with heaters that use the common "blue wire" serial protocol (25,000 baud, 24-byte frames, as in the Afterburner project).

Wire colours can differ, so measure before you connect anything. If blue idles above 5.5 V, stop: this circuit is not suitable.

## Status

| Feature | State |
|---|---|
| Reading the heater: state, level, case temperature, voltage | Works, checked on a real heater |
| Fault codes | Decoded from another project's documentation, not seen on this heater yet |
| Room temperature and humidity (AHT10) | Works |
| Home Assistant sensors through MQTT discovery | Works |
| **Controlling the heater** (power, level, fan) | **Experimental: written, but not yet tested on a real heater** |

Control is off by default. It also needs a jumper (JP1) fitted and the original controller unplugged. Without the jumper the ESP can only listen.

## Hardware

- ESP32-C3 Super Mini
- 4-channel level shifter (BSS138)
- AHT10 temperature and humidity sensor
- 100 Ω resistor, BAT43 or 1N5819 Schottky diode, 2-pin header with a jumper
- Isolated 5 V USB-C power supply (a CE-marked phone charger)

ESP32 pins are **not** 5 V tolerant, so do not connect the blue wire directly to the ESP. Read [hardware/wiring.md](hardware/wiring.md) first, including the measurements to make before you connect. The schematic is [hardware/schematic.svg](hardware/schematic.svg).

## Build and flash

You need [PlatformIO](https://platformio.org/).

1. In `firmware/include/`, copy `secrets.example.h` to `secrets.h`. Fill in your Wi-Fi (2.4 GHz only) and MQTT details.
2. Connect the ESP by USB, then run this in the `firmware/` folder:
   ```
   pio run -t upload
   ```
3. Open `http://diesel-heater.local/`. With MQTT set up, the heater also appears in Home Assistant by itself.

Later updates can go over Wi-Fi: run `pio run`, then `python tools/ota_upload.py`.

**Never share a firmware file you built yourself.** It contains your Wi-Fi and MQTT passwords.

## Documentation

- [docs/protocol.md](docs/protocol.md): the heater's bus protocol
- [docs/protocol-capture.md](docs/protocol-capture.md): how to record and check the protocol on your heater
- [docs/phase2-control.md](docs/phase2-control.md): how control works, failsafes, first-run test

## Credits

- [lglaeser/VEVOR-CY29-ESPHome](https://github.com/lglaeser/VEVOR-CY29-ESPHome): documentation of the same protocol
- sashko2000/diesel-heater-esphome: the temperature formula

This project is not affiliated with or endorsed by Vevor.

## License

[MIT](LICENSE). Provided "as is", without warranty of any kind.
