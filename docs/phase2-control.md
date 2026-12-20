# Phase 2: the ESP controls the heater (design proposal)

Status: approved 2026-12-20. **Stage 1 is built** (firmware 0.9, `src/heater.cpp`): the read-only sensors below, decoded from the panel's traffic. Stage 2 (the command entities, Control switch and failsafes) is not built yet.

Stage 1 details:
- `level` is `null` when the status word's low nibble is 6. That happens in the panel's constant-temperature mode (`2C46`), which the JSON reports as `"mode":"auto"`. Manual levels 1–6 come with `"mode":"manual"`.
- The State sensor carries the whole JSON as attributes: `phase` (e.g. "glow plug burn-off", "fan cooling"), `mode`, `status`, `run_info` (7xxx reply, meaning unknown).
- The decoding rules were checked against the whole marked session of 2026-12-19.

## Decisions

- **The ESP replaces the panel; it is not connected alongside it.** The bus has one master. The panel polls without pause (idle: a 1 s cycle with only a 300 ms gap; a command plus its reply needs about 350 ms). The panel would also fight the ESP: in thermostat mode it sends its own `B2` when the room temperature crosses its setpoint. WAGO connectors make switching back to the panel a 1-minute job.
- **The thermostat runs in Home Assistant**, with the ESP's AHT10 (`sensor.diesel_heater_temperature`). The ESP only executes commands and enforces the failsafes below.
- **Two firmware stages, both safe to flash before any rewiring:**
  1. Listen-only heater entities: state, level, case temperature, voltage and fault, decoded from the panel's own traffic. The HA dashboard can be built and tested on real data now.
  2. Transmit and control code behind a **Control** switch that defaults to off and is stored in flash. With JP1 open, transmitting is physically impossible anyway.

## Hardware change (Phase 2)

The transmit path is already on the board: GPIO4 → JP1 → D4 (BAT43, cathode towards GPIO4) → U3 LV1 → BSS138 → R1 → BLUE. GPIO4 low pulls BLUE low; GPIO4 high leaves the line to the pull-ups (open-drain). No new parts are needed.

1. Make sure the heater is in **standby**: not running and not in the ~6 min cool-down.
2. At the WAGOs, disconnect the panel's BLUE, RED and BLACK. Keep the panel's wires together for switching back.
3. Heater RED: insulate it (variant A, ESP on USB power). BLUE and BLACK stay connected to the ESP.
4. Check BLUE idles at about 5 V with the panel gone. U3's 10 kΩ pull-up to 5 V holds it high even if the pull-up was in the panel.
5. Fit the JP1 jumper.
6. In HA, turn **Control** on. The ESP starts polling. It checks every transmitted frame against what its own receiver (GPIO3) reads back. If they don't match, it stops transmitting and reports `tx_fault`.

To switch back: turn Control off, remove JP1, reconnect the panel.

## Home Assistant interface (MQTT discovery, device "Diesel Heater")

The heater data has its own topic, published on every change plus once a minute. The existing `/state` keeps its 1-minute rhythm.

`diesel_heater_d264/heater` (retained JSON):

```json
{"state":"running","level":3,"case_temp":182.4,"voltage":12.9,"fault":0,
 "status":"2C42","control":true,"master":"esp"}
```

| Entity | Type | Source / values |
|---|---|---|
| `sensor.diesel_heater_state` | enum | `standby`, `starting`, `running`, `stopping` (cool-down), `fan_only`, `fault`, `no_reply`, `unknown` |
| `sensor.diesel_heater_level` | number | from the status word (low nibble + 1); range to be confirmed (levels 3–4 seen; probably 1–6) |
| `sensor.diesel_heater_case_temperature` | °C | `BE` reply, NTC formula |
| `sensor.diesel_heater_supply_voltage` | V | `BD` reply / standby status nibble |
| `sensor.diesel_heater_fault` | number | `3xxx` low bits (0 = none; 3 = E-04 fuel pump per lglaeser) |
| `sensor.diesel_heater_status_word` | text, diagnostic | raw `2xxx` word |
| `sensor.diesel_heater_bus_master` | text, diagnostic | `panel`, `esp`, `none` |
| `switch.diesel_heater_power` | switch | `ON`/`OFF`; idempotent (see below) |
| `number.diesel_heater_level_setting` | 1..max | ESP steps with `B3`/`B4` until the level matches |
| `button.diesel_heater_level_up` / `_level_down` | button | one `B3` / `B4` |
| `switch.diesel_heater_fan_only` | switch | `B8`, only from standby |
| `switch.diesel_heater_control` | switch, config | transmitting allowed; default off |

Command topics: `diesel_heater_d264/heater/power/set`, `.../level/set` (number, `UP` or `DOWN`), `.../fan/set`, `.../control/set`.

**Power is idempotent.** `B2` is a toggle, so the ESP sends it only when it changes the state: `ON` from standby, `OFF` from starting or running. `ON` during cool-down waits until standby. A repeated `ON` from an HA automation can never stop the heater.

## Failsafes

| Situation | Behaviour |
|---|---|
| Wi-Fi or MQTT down | The ESP keeps polling (the poll loop is local and doesn't depend on the network). If the heater runs and HA stays unreachable for 15 min, the ESP stops it. |
| Room too warm (AHT10 > 30 °C) or AHT10 failing | The ESP stops the heater. |
| ESP restart | It polls first and adopts the heater's current state; it never sends `B2` at boot. |
| Heater fault (`3xxx`) | Reported; no automatic restart. |
| Another master on the bus (commands it didn't send) | It stops transmitting and reports `master: panel`. |
| Heater doesn't answer | `no_reply` after 10 s. |

**To test before relying on it:** what the heater does when the polling stops (ESP dead, power cut). Many of these heaters stop after a communications timeout; others keep running. The firmware will have a `poll pause <s>` command to test this in a controlled way, first in standby, then while running.

## HA thermostat advice

A start costs ~2 min of glow plug and a stop ~6 min of cool-down, and frequent short runs soot up the burner. Use level modulation inside the band (step the level down as the room nears the setpoint) and stop only above the upper band. Also keep a minimum run time (e.g. 20 min) and a minimum off time.
