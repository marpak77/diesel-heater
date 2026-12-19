# Heater bus protocol (as measured on this Vevor heater)

**Status (2026-12-19):**
- Physical layer and framing: confirmed.
- Main commands and status replies: confirmed by a marked capture session.
- Temperature: confirmed against the phone app.
- Still unknown: the meaning of a few rare messages.

**Sources:**
- Idle captures on 2026-12-17.
- Marked session on 2026-12-19, 14:23–15:02: start, run, level up/down, stop, fan-only. The log is `\\HOMEASSISTANT\share\diesel_heater\bus-2026-12-19.jsonl`.
- Reference values from the heater's Bluetooth app ("Heater5857").
- The open-source project [lglaeser/VEVOR-CY29-ESPHome](https://github.com/lglaeser/VEVOR-CY29-ESPHome) documents the same protocol. Our capture agrees with it wherever both cover the same thing.

## Not the Afterburner protocol

The common "blue wire" protocol does **not** apply. That protocol is UART at 25000 Bd, with 24-byte frames starting 0x76 0x16 and a CRC-16/MODBUS check. At 25000 Bd this bus decodes only as single 0x00 bytes with framing errors.

## Physical layer: pulse-length code

| Element | LOW | HIGH |
|---|---|---|
| Sync (start of message) | 30.0 ms | – |
| Bit 1 | 4.0 ms | 8.0 ms |
| Bit 0 | 8.0 ms | 4.0 ms |
| End of message | – | 1.1–4 ms, then the next sync |
| Pause after each cycle | – | 300 ms |

- After the sync, each bit is a 12 ms cell: HIGH first, then LOW. Bits are sent most significant bit first.
- The idle line is HIGH.
- Timing is very stable: ±30 µs.
- The polarity is confirmed. Decoded this way, the voltage reads 13 V and the temperatures match the app.
- **Noise:** while the glow plug and fan run, the line carries heavy spikes, and firmware 0.6 lost most messages.
  - Firmware 0.7 samples every 100 µs through an up/down counter, which ignores short spikes.
  - Verified on a full heater run: no messages lost.

## Message structure

The controller sends a 1-byte command, and the heater answers with a 2-byte reply. The **high nibble of the reply says what kind of reply it is**:

| Reply | Meaning |
|---|---|
| `2xxx` | status word (see below) |
| `9xxx` | temperature: low 10 bits = NTC ADC value |
| `Axxx` | supply voltage: low byte = volts (`A00D` = 13 V, `A00C` = 12 V) |
| `3xxx` | fault (from lglaeser: `3001`–`3009`, `3003` = E-04 fuel pump). Not seen here yet |
| `7xxx` | reply to `B6` while running (`7002`–`7004`); meaning of the low bits unknown |

**At idle** the cycle repeats every ~1.0 s: `B6 → 2xxx`, `BE → 9xxx`, then a 300 ms pause. `BD → Axxx` is sent now and then. That makes 240 messages a minute.

**While the heater runs** (from start to the beginning of the stop), the cycle takes 2.0 s and carries 6 messages, so 180 a minute:

```
B6 → 7004          status poll now answered with a 7xxx reply
(650 ms pause)
70 → 2C46          the 2xxx status word moves to command 70
BE → 9xxx   or   BD → A0xx   (alternating)
```

Verified on 2026-12-19 15:15–15:27: 179–181 decoded messages a minute with firmware 0.7, and none broken.

## Commands (controller → heater)

| Cmd | Meaning | Evidence |
|---|---|---|
| `B6` | status poll | every cycle |
| `BE` | temperature request | every cycle |
| `BD` | voltage request | occasional, reply `A00D` |
| `B2` | power toggle: start / stop | 14:23:46 start, 14:44:44 start, 14:53:59 stop |
| `B3` | level up | 14:51:26, `2C42` → `2C43` |
| `B4` | level down | 14:52, `2C43` → `2C42` |
| `B8` | fan-only (ventilation) toggle | 15:00:46 on, 15:02:14 off (not in any published table) |
| `93` | probably "manual mode / set level" | sent when the app switched to "Ręcznie" (manual); heater went `2C46` → `2C42` |
| `70` | status poll while running (reply `2xxx`) | every 2 s cycle while running |
| `71` `72` | unknown | single occurrences around start-up and running |

**The setpoint never appears on the bus.** In constant-temperature mode the controller keeps the setpoint and measures room temperature itself. It runs its own thermostat by sending `B2`; the stop at 14:38:39 happened when ambient 18 °C rose above the setpoint of 16 °C.

Room (ambient) temperature isn't on the bus either.

## Status word `2xxx` (reply to `B6`)

| Value | Phase |
|---|---|
| `200D` | standby; low nibble = supply voltage in volts (13 V) |
| `2046` → `2846` → `2946` → `2D46` | start: request → fan → glow plug → glow + fuel |
| `2C46` | running, constant-temperature mode (start to here: about 2 min 15 s) |
| `2C42`, `2C43` | running in manual mode at level 3 and level 4, so the low nibble = level − 1 |
| `24C0` → `2CC0` → `29C0` → `28C0` → `200D` | stop: 1 s → ~7 s → ~52 s with the glow plug on (burns off residue) → ~4.6 min fan cooling → standby. About 5.7 min in total |
| `2082` → `2882` → `280D` → `200D` | fan-only on, running, then off |

Bits 4–11 look like flags: `0x80` = fan, `0x10` = glow plug, matching lglaeser. The others aren't certain yet.

## Temperature `9xxx` (reply to `BE`)

The low 10 bits are an NTC ADC value. The formula below comes from sashko2000/diesel-heater-esphome; it was published for a similar heater and fits ours:

```
raw  = reply & 0x3FF
T[K] = 4055.85 / (ln(1023 / raw - 1) + 12.0813)
```

| App "temperatura skorupy" (case) | Bus | Decoded |
|---|---|---|
| 10 °C | `9064` (raw 100) | 10.4 °C |
| 100 °C | `9307` (raw 775) | 97.5 °C |
| 200 °C | `93E4` (raw 996) | 205.5 °C |
| 236 °C | `93ED` (raw 1005) | 230.1 °C |

The two readings during the fast cool-down at 14:41–14:44 were off by 20 °C or more. The app updates more slowly, and the marker was pressed after reading the app.

## What this means for Phase 2

The controller has no direct control of fan speed or pump rate. It can only:
- toggle power (`B2`);
- step the level up and down (`B3`, `B4`);
- toggle fan-only (`B8`);
- poll status, temperature and voltage (`B6`, `BE`, `BD`).

The heater runs its own combustion control. An ESP replacing the controller would:
- poll every second the same way;
- do the thermostat itself with the AHT10 room temperature, using `B2` and the level commands.
