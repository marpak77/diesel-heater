# Phase 2: the ESP controls the heater

Status, 2026-12-20:
- **Stage 1 is built** (firmware 0.9, `src/heater.cpp`): the read-only sensors below, decoded from the panel's traffic.
- **Stage 2 is built** (firmware 0.10, now 0.11, `src/control.cpp`, transmitter in `src/bus.cpp`).
  - **Tested** with the panel still connected and JP1 open: with Control on, the ESP saw the panel within 2 s, stayed silent (status `panel`) and ignored commands.
  - **Not tested yet:** transmitting, and the heater's response to the ESP. That needs the rewiring, then the first-run test below.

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

## First run after the rewiring (heater in standby)

Watch `http://diesel-heater.local/frames?n=40` and the State / Control status sensors.

1. Control on: status goes `waiting` → `active` after 3 s of quiet bus.
   - The log shows the ESP's own `B6`, `BE` and `BD` with the heater's replies, and `master: esp`.
   - If it goes `tx_fault` instead: check JP1 and D4 (cathode towards GPIO4).
2. Poll-loss test in standby: send `poll pause 30` to `/cmd`. Note what the heater does without polls, and whether it answers normally afterwards.
3. Fan-only on, then off: `B8` both times, `2082 → 2882`, then `280D → 200D`.
4. Power on: `B2`, then starting.
   - If the heater starts in thermostat mode (status `2046`, B6 answered with `7xxx`), the ESP adds the `70` poll and sends `93` once it is running, to switch to manual.
   - Check that the level becomes known.
5. Level up/down, then power off: the stop runs ~6 min to `200D`.
6. Poll-loss test while running (optional, short: `poll pause 20`). It shows whether the heater stops on its own if the ESP dies.

### Results of the first run (2026-12-30)

| Step | Result |
|---|---|
| Control on | `active` within a few seconds, `200D`, 13 V, every poll answered |
| Fan only | on `2882`, off `280D` → `200D` |
| Power on | started in manual mode at level 3 (`2842` → `2942` → `2D42` → `2C42`), running after about 2 min 15 s. `93` was not needed, so it is still untested |
| Level up / down | 3 → 4 → 3 (`2C43`, `2C42`) |
| Power off | `2CC0` → `29C0` → `28C0` → `200D` in about 5 min; peak case temperature 186 °C |
| Poll pause 20 s in standby | heater stayed in standby and answered normally afterwards |
| Poll pause 20 s while running (level 3) | **the heater kept burning** and answered normally afterwards. Longer silences are not tested, so assume it does not stop by itself if the ESP dies |

- On the built board JP1 is a permanent connection (D4 cathode straight to GPIO4). Only the Control setting keeps the ESP from transmitting, so turn Control off before reconnecting the panel.
- Before the run the line was stuck LOW and picked up 50 Hz hum: the LV1 → GPIO3 wire was broken.
- Fixed in firmware 0.11: a `poll pause` that arrived while the ESP was sending made it take its own echo for a foreign command. The pause now starts between two poll cycles.
- Fixed in firmware 0.11: one broken 1-byte frame (`00`) per poll cycle. The receiver took the ~23 ms quiet gap before `BE`/`BD` for a sync pulse. Checked in standby on the heater: 0 errors in 144 frames.

## How the ESP polls (stage 2)

- **Cycle, imitating the panel:** `B6`, then `BE` (every 10th cycle `BD`), then a 300 ms pause. That is about 1 s per cycle, the same as the panel in standby and in manual mode.
  - When `B6` is answered with `7xxx` (heater in the panel's thermostat mode), the ESP adds `70` after a 650 ms gap, as the panel does, because the status word comes with `70` in that mode.
- **Commands:**
  - Each command (`B2`, `B3`, `B4`, `B8`, `93`) goes into the cycle after `B6`.
  - `B2`/`B8`/`93` are retried at most 3 times, 6 s apart, and only while the status shows no effect.
  - Level steps are 2.5 s apart, at most 8 per request.
- **Before every frame** the line must have been HIGH for 5 ms.
  - If it stays busy for 1.5 s, or a valid command arrives that the ESP did not send, the ESP stops at once (status `panel`). It resumes after 3 s of silence.
  - Three missing or garbled echoes of its own frames in a row give `tx_fault`, with a retry after 30 s.
- **The Control setting is stored in flash.** After a restart the ESP takes the bus back within ~3 s; it never sends `B2` at boot.
- **While Control is active**, `/edges`, baud and receiver-mode changes are refused, and so is the automatic noise snapshot: each would stop the polling.

`/cmd` commands (MQTT `diesel_heater_d264/cmd`):
- `control on|off`
- `power on|off`
- `level <1-6>|up|down`
- `fan on|off`
- `poll pause <1-300>` (test)
- `send <hex>` (one raw command, test)
- `wifi test <10-1800>` (simulated Wi-Fi outage in s, standby only)

Everything except `control` and `wifi test` is refused unless the status is `active`.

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
| `sensor.diesel_heater_control_status` | text, diagnostic | `off`, `waiting`, `panel`, `active`, `paused`, `tx_fault` |
| `sensor.diesel_heater_safety_stop` | text, diagnostic | `stop_reason` in the JSON: `none`, `ha_silent`, `room_hot`, `room_sensor`; kept until the next power on (firmware 0.12) |
| `sensor.diesel_heater_last_command` | text, diagnostic | last command other than the polls (hex); `last_cmd_by` in the JSON says panel or esp |

Command topics: `diesel_heater_d264/heater/power/set`, `.../level/set` (number, `UP` or `DOWN`), `.../fan/set`, `.../control/set`.

**Heartbeat (firmware 0.12):** HA publishes to `diesel_heater_d264/ha_heartbeat` every minute, not retained (`automation.diesel_heater_ha_heartbeat`). Without that automation the ESP stops every run after 15 min. `/json` shows the seconds since the last one as `ha_silent_s`. Home Assistant Core restart tested in standby on 2026-12-30: back in about 31 s, heartbeats 66 s apart across the restart, MQTT stayed connected, no new bus errors. Not tested: a restart while burning, and the 15 min stop itself.

**Power is idempotent.** `B2` is a toggle, so the ESP sends it only when it changes the state: `ON` from standby, `OFF` from starting or running. `ON` during cool-down waits until standby. A repeated `ON` from an HA automation can never stop the heater.

## Failsafes

| Situation | Behaviour |
|---|---|
| Wi-Fi or MQTT down | The ESP keeps polling (the poll loop is local and doesn't depend on the network). No heartbeat arrives either, so the next row applies. |
| Home Assistant silent: no `ha_heartbeat` for 15 min (HA down, hung or restarting, MQTT or Wi-Fi down) | The ESP stops a starting or running heater and refuses `power on` until a heartbeat arrives. Counted from boot if none ever came. Fan-only and cool-down are left alone. |
| Room too warm (AHT10 > 30 °C) or AHT10 failing for 2 min | The ESP stops the heater. |
| Heater still running 60 s after a safety stop | The stop is sent again. |
| ESP restart | It polls first and adopts the heater's current state; it never sends `B2` at boot. |
| Heater fault (`3xxx`) | Reported; no automatic restart. |
| Another master on the bus (commands it didn't send) | It stops transmitting and reports `master: panel`. |
| Heater doesn't answer | `no_reply` after 10 s. |

**To test before relying on it:** what the heater does when the polling stops (ESP dead, power cut). Many of these heaters stop after a communications timeout; others keep running. The firmware will have a `poll pause <s>` command to test this in a controlled way, first in standby, then while running.

## Wi-Fi link (firmware 0.13 to 0.15)

On 2026-12-31 firmware 0.12 stayed offline for 20 min after a mesh node dropped out, until the ESP was power-cycled. It relied on the Arduino core's auto-reconnect, which does not retry after some disconnect reasons (e.g. a node steering the client away), and it had no check for a link that looks connected but passes no traffic. Which of the two happened is not known: the log was lost with the power cycle.

`wifi_link.cpp` now runs in its own task, so scans and retries don't stall the heater polling. It counts from the last proof that the network answers: a live MQTT session, or the broker or the router (port 53) answering a TCP connection.

| Time without an answer | Action |
|---|---|
| link reported lost | reconnect at once, then after 5, 10, 20, 40, 60, 60... s, without limit. Each try disconnects, scans all channels and joins the strongest node |
| 2 min while "connected" | treated as lost (`NO_ANSWER`), reconnect as above |
| 5 min, then every 5 min | Wi-Fi driver stopped and started |
| 15 min | ESP reboot, only if the heater has been in `standby` for 60 s. If that didn't help, the next one is after 60 min |

- Broker down but router answering is not a Wi-Fi fault: no reconnect, no reboot.
- With the heater unpowered (`no_reply`) or Control off without a panel (`unknown`) there is no reboot; the other steps still run.
- The 15 min Home Assistant stop is unchanged and runs independently.
- `/state` and `/json`: `wifi_reconnects`, `wifi_last_disconnect` (cause of the last outage, kept over the reboot), `wifi_retry_reason`, `wifi_last_outage_s`, `wifi_driver_restarts`, `wifi_reboots`, `wifi_bssid`, `wifi_channel`, `reset_reason`, `uptime_s`. HA entities: Wi-Fi reconnects, last disconnect, last outage, node, reset reason, uptime.
- `wifi test <10-1800>` in `/cmd` simulates an outage of that many seconds (standby only): the ESP looks for a network that doesn't exist.

**First test (0.13, standby, 2026-12-31):** `wifi test 60` reconnected by itself after 90 s and 5 tries. But while the link was down 19 of 86 bus frames broke, and control went to `tx_fault` twice for 30 s at a time; after the reconnect there were no new errors. Without a link the radio (scans, probably also modem sleep) holds up the CPU's interrupts, and until 0.13 the 100 us timer interrupt made the pulses the ESP sends. A stretched pulse can turn one command into another (`B6` and `B2` differ in one bit), so this was a safety problem in every Wi-Fi outage, probably also with older versions.

**0.14 changes:**
- The RMT peripheral sends the frames: the whole frame is in hardware, so interrupts can't bend it.
- The receiver measures pulse widths by the clock instead of counting samples.
- No new poll cycle starts while the radio scans and joins (about 3 s per try, 8 s at most; the heater kept burning through 20 s).
- Modem sleep is off while there is no link.
- `sample_gap_max_us` in `/json` and in the "wifi: back" log line shows how long interrupts were held up.

**0.14 was faulty** (on the ESP 2026-12-31, 19:10 to 19:11, standby): it never sent a frame and pulled the bus LOW for 1.5 s at a time, about 7 times, until Control was switched off. On the ESP32-C3 the RMT idles LOW until its first transmission, whatever `init_level` says, because the driver latches the idle level only when a frame starts. **0.15** sends one dummy frame with the pin disconnected first, and lets go of the line at once if it goes LOW when the transmitter is connected.

**0.15 results (2026-12-31, standby, simulated outages):**

| Test | Reconnected after | Tries | Broken frames | Longest sample gap |
|---|---|---|---|---|
| `wifi test 60` | 91 s | 5 | 0 of about 300 | 150 us |
| `wifi test 400` | 407 s, incl. one driver restart | 10 | 0 of about 1500 | 143 us |

Control stayed `active`; the longest pause between polls was 4.2 s. With modem sleep off, even the scans hardly delay the interrupts, so modem sleep without a link was most likely what broke the frames in 0.13.

First burn with 0.15 (2026-12-31, 19:35, thermostat): start in 2 min 10 s, level 6 down to 3, 0 broken frames of about 2300 in 10 min, Wi-Fi connected throughout.

**Not tested yet:** a real mesh node or router restart, "connected" without traffic, the 15 min reboot, and any Wi-Fi loss while the heater burns.

## HA thermostat advice

A start costs ~2 min of glow plug and a stop ~6 min of cool-down, and frequent short runs soot up the burner. Use level modulation inside the band (step the level down as the room nears the setpoint) and stop only above the upper band. Also keep a minimum run time (e.g. 20 min) and a minimum off time.
