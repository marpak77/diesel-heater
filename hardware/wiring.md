# Wiring v0.3: ESP32-C3 ↔ Vevor diesel heater (mains USB-C power)

Schematics (open in a browser):
- [schematic-final.svg](schematic-final.svg): **final wiring (Phase 2)**: panel disconnected, JP1 fitted, USB-C power, with a check list and connection order.
- [schematic.svg](schematic.svg): **variant A**, ESP powered from a mains USB-C charger (this document's main text).
- [schematic-12v.svg](schematic-12v.svg): **variant B, NOT USED**, ESP powered from the heater's RED, assuming 12 V. On this heater RED measures 5 V. See [Power variant B](#power-variant-b-from-the-heaters-12-v) below.

The signal wiring (data line, level shifter, AHT10) is identical in both variants; only the power input differs.

## Goal

- **Phase 1:** tap the ESP into the heater's 3-wire controller harness in parallel with the original 5-button LCD controller, and only **listen**: decode the bus and send read-only data to Home Assistant.
- **Phase 2:** unplug the original controller. The ESP becomes the bus master: it controls the heater over the bus, uses the AHT10 for thermostat control, and talks to Home Assistant over Wi-Fi.

## Parts

| Ref | Part | Status |
|---|---|---|
| U2 | ESP32-C3 Super Mini | have |
| U3 | 4-ch bidirectional level shifter (BSS138, 10 kΩ pull-ups both sides) | have |
| U4 | AHT10 module (I2C, 0x38) | have |
| U1 | 5 V USB-C mains power supply (phone charger, ≥ 1 A, isolated, CE-marked) + USB-C cable | have / to buy |
| R1 | 100 Ω resistor in the data line | to buy |
| D4 | BAT43 (or 1N5819) Schottky: TX open-drain diode | to buy |
| JP1 | 2-pin header + jumper (TX enable) | to buy |
| – | Wire taps / T-splice for the 3-wire harness, perfboard, enclosure | to buy |

## Heater harness (3-wire controller bus)

| Wire | Function |
|---|---|
| RED | Supply to the controller: **5 V measured** on this heater (2026-12-29), not the battery voltage (12–14 V) first expected. How much current it can supply is unknown. **Not used by the ESP board.** |
| BLACK | GND |
| BLUE | Single-wire, half-duplex serial data, idles ≈5 V |

Only **BLUE** and **BLACK** are tapped for the ESP board; RED stays between the heater and the original controller. Don't cut the original harness. Use a piggy-back connector or wire taps so it can be undone. In Phase 2 the original controller is unplugged and RED is left unconnected (insulate it).

## Pin map (ESP32-C3 Super Mini)

| GPIO | Net | Connected to |
|---|---|---|
| USB-C | power in | U1 mains power supply (or a PC for flashing/logging) |
| 5V | +5V (**output**: USB VBUS) | U3 HV |
| GND | GND | common ground (heater BLACK) |
| 3V3 | +3V3 (output of the on-board LDO) | U3 LV, U4 VIN |
| GPIO3 | HTR_RX (UART1 RX) | U3 LV1 |
| GPIO4 | HTR_TX (UART1 TX) | JP1 → D4 cathode; D4 anode → U3 LV1 |
| GPIO6 | I2C SCL | U4 SCL |
| GPIO7 | I2C SDA | U4 SDA |
| GPIO8 | on-board LED (strapping): leave free | – |
| GPIO9 | BOOT button (strapping): leave free | – |
| GPIO2 | strapping: leave free | – |
| GPIO20/21 | UART0 (boot log): leave free | – |
| GPIO0/1/5/10 | free (spare: e.g. battery ADC, relay, button) | – |

In firmware these pins are defined only in [`firmware/include/pins.h`](../firmware/include/pins.h). Keep that file and this table in step.

## Connection list (net by net)

**Power**
230 V mains → U1 USB-C power supply → USB-C cable → U2 USB-C port. Heater RED is not connected to the ESP board.

**+5V**
U2 `5V` pin (USB VBUS, an output here) → U3 `HV`. Nothing else may feed this pin while USB is plugged in.

**+3V3**
U2 `3V3` pin → U3 `LV` and U4 `VIN`.

**GND (heater BLACK)**
BLACK splice → U2 GND pin, U3 GND (both sides), U4 GND.
The GND wire from U2 to BLACK is **required**: it is the only common reference between the mains-powered ESP and the heater. Without it the data line doesn't work. Run it right next to the BLUE wire.

**HTR_DATA (heater BLUE)**
BLUE splice → R1 (100 Ω) → U3 `HV1`.
U3 `LV1` → U2 GPIO3 (RX), and also → D4 **anode**. D4 **cathode** → JP1 → U2 GPIO4 (TX).
U3 channels 2–4 are unused (leave open).

**U3 pin order** (common blue 4-ch BSS138 module; check your board's silkscreen):
- HV side: `HV1 · HV2 · HV · GND · HV3 · HV4`.
- LV side: `LV1 · LV2 · LV · GND · LV3 · LV4`.

U3 needs all four supply pins connected:
- `LV` → ESP `3V3`
- `HV` → ESP `5V`
- `GND` (LV side) → ESP `GND`
- `GND` (HV side) → heater BLACK

Without `LV` the MOSFETs never switch. The schematics draw every one of these as a wire (no net labels).

**I2C**
U2 GPIO6 → U4 SCL, U2 GPIO7 → U4 SDA. The AHT10 module already has pull-ups, so no extra resistors are needed.

## Why it is built this way

- **Level shifter on the data line:** the BLUE wire idles at ≈5 V, and ESP32-C3 GPIOs are **not** 5 V tolerant. The BSS138 channel is bidirectional and open-drain-friendly, so it passes both the heater's frames and (in Phase 2) ours. Its 10 kΩ pull-up in parallel with the heater's own pull-up is harmless. At ~25 kbaud the rise time (10 kΩ × cable capacitance ≈ 2 µs) is well under one bit (40 µs).
- **D4 + JP1 (TX):** the bus is one wire shared by both directions, so TX must never drive it high. The diode makes GPIO4 "pull-down only" (open-drain style); the pull-ups make the high level. JP1 open = no electrical path from TX to the bus, which makes Phase 1 truly passive regardless of firmware bugs. Alternative: configure GPIO4 as open-drain in software and replace D4 with a wire (keep JP1).
- **R1 100 Ω:** limits current if two drivers collide and damps ringing on the harness.
- **Mains USB-C supply as U1:** the ESP is independent of the heater's supply, so no fuse, buck converter or surge protection is needed on the ESP side. The supply **must be isolated** (every proper CE-marked phone charger is), because its 5 V output side is tied to the heater's GND. Never use a non-isolated "capacitive dropper" supply or a bare mains module without isolation.
- **5V pin as an output:** on the Super Mini this pin is tied to USB VBUS, so with USB-C plugged in it carries the supply's 5 V. That is exactly the level the U3 HV side needs. To flash or log from a PC, unplug the mains supply and plug the PC into the same USB-C port. Never connect two 5 V sources at once.
- **ESP powered, heater off:** U3's 10 kΩ pull-up holds BLUE at 5 V even when the heater has no power. That's about 0.5 mA into the ECU's data pin, which is harmless, but don't leave the ESP connected to a heater that is disassembled or being serviced.
- **Where to put the ESP:** keep it close to the heater harness and run the USB cable (up to 2–3 m) to the mains socket, not a long BLUE/BLACK pair. A short data line is more reliable.
- **AHT10 on 3.3 V:** the sensor is a 1.8–3.6 V part. Powering the module from 3V3 keeps the I2C levels at 3.3 V, so no shifter is needed.

## Measurement checklist (before connecting anything)

1. Heater powered, original controller connected and on. BLACK = meter COM.
2. RED → 5 V measured on this heater (2026-12-29). The ESP board doesn't use it.
3. BLUE at idle → expect ≈5 V (DC meter shows a little less during traffic). U3 HV must equal this idle level.
4. If BLUE idles above 5.5 V, **stop**: this interface needs a different design.
5. With USB-C plugged in, ESP `5V` pin → GND should read 4.7–5.1 V.
6. First power-up on the bench: ESP on USB, heater not connected, JP1 open. Check that the AHT10 reads and Wi-Fi connects.
7. 12 V or 24 V heater: nothing changes. The ESP side only sees GND and the 5 V data line.

## Power variant B (from the heater's 12 V)

> **Not used (decided 2026-12-29).** RED on this heater measures 5 V, so the 12 V → 5 V converter below can't run from it. The ESP stays on mains USB-C (variant A). This section is kept for reference, for a heater whose RED carries 12–24 V.

Use this when there is no mains socket (vehicle, camper). Schematic: [schematic-12v.svg](schematic-12v.svg).

**Power tree:** heater RED 12 V → F1 1 A → D1 SS34 → (D2 TVS to GND) → U1 buck 12/24 V → 5 V USB → USB cable → ESP USB-C → ESP `5V` pin (output) → U3 HV. The ESP's on-board 3.3 V regulator (usually an ME6211, 500 mA) → `3V3` pin → ESP32-C3, U3 LV and the AHT10.

**Why no separate 3.3 V module:** the AHT10 draws < 1 mA and the level shifter almost nothing. The ESP32-C3's Wi-Fi peaks at about 350 mA, which is within the on-board regulator's 500 mA. A second 3.3 V regulator would only add noise and parts.

**Extra parts (on top of variant A's signal parts):**

| Ref | Part | Notes |
|---|---|---|
| U1 | 12–24 V → 5 V USB buck module | Candidates on Allegro: "Przetwornica StepDW USB 5V 3A z 12V–24V OSKJ" (USB-A socket, 27×15 mm, about 8–9 zł; use a short USB-A→C cable), or "Ładowarka ACS step-down 5V 5A" SD24V5V5AUSB (8–35 V in, has a USB-C plug, about 45 zł). Check the input range covers your voltage; some 3 A modules stop at 22 V. Cheap modules are rated "3 A max", about 2 A continuous, which is plenty (the ESP needs < 0.5 A). |
| F1 | 1–2 A mini blade fuse + inline holder | as close to the RED tap as possible (2 A chosen: 1 A mini fuses are hard to find) |
| D1 | 1N5819 (THT) or SS34 (SMD) | reverse-polarity protection (~0.4 V drop, irrelevant at 12 V) |
| D2 | P6KE18A (THT) or SMBJ18A (SMD) TVS; P6KE33A / SMBJ33A for 24 V | clamps vehicle spikes before U1 |

The shopping list with Allegro links is in [shopping-list.md](shopping-list.md).

**Wiring:**
- RED splice → F1 → D1 anode. D1 cathode → node → U1 IN+.
- D2 goes from the node to GND, with the bar (cathode) on the node.
- U1 IN− → BLACK.
- U1 USB output → USB cable → ESP USB-C.
- Everything else (BLUE, BLACK, U3, U4, D4, JP1) is the same as variant A.

**Checks before using it:**
1. RED–BLACK reads 12–14 V (24–28 V on 24 V units), **also with the heater switched off**. The ESP needs permanent power to switch the heater on. If RED is only ≈5 V or switches off together with the heater, use variant A (mains) or take 12 V from the heater's battery feed after its fuse.
2. Bench-test U1 from a 12 V supply. The USB port must give 5.0–5.2 V **before** you plug in the ESP.
3. To flash or log from a PC, unplug U1's cable and plug the PC into the same port. There is only one USB-C port, so two sources can't be connected at once.
4. Standby drain: the ESP uses about 0.5–1 W continuously (~40–80 mA at 12 V, about 1–2 Ah/day). On a vehicle battery that isn't charged daily, plan for a low-voltage cut-off or deep sleep later.

## Protocol notes (to verify in Phase 1)

Community reverse-engineering of these Chinese "blue wire" heaters (e.g. the Afterburner project) describes a 25 000 baud, 8N1, half-duplex bus. The controller sends a 24-byte frame and the heater answers with a 24-byte frame, about once per second. The heater's frame includes supply voltage, fan speed, pump frequency, glow-plug current and heat-exchanger temperature. Treat this as a hypothesis: confirm the baud rate and framing with a logic analyser or scope on the 3.3 V side (U3 LV1) before writing the decoder.

## Placement

- Put the ESP board in a small enclosure near the harness, away from the heater's hot parts and exhaust.
- Mount the AHT10 in the cabin air that the thermostat should control: away from the hot-air outlet, the ESP and direct sun. Up to ~1 m of twisted cable is fine.
- The Super Mini's chip antenna is weak, so keep it away from metal panels for reliable Wi-Fi to Home Assistant.
