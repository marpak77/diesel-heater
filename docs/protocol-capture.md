# Capturing the heater bus (Phase 1)

Goal: record the traffic between the Vevor heater and its 5-button controller, and prove
we understand it before the ESP ever sends anything (Phase 2).

This heater uses a **pulse-length code, not UART**. What is known so far is in
`protocol.md`. The ESP (firmware 0.6+) decodes it by itself, without a PC:

| Where | What | How long |
|---|---|---|
| ESP RAM | last ~1200 messages and markers | about 5 min of traffic (4 messages/s); lost on reboot |
| `http://diesel-heater.local/frames` | that log as text (`?n=50` for the last 50) | – |
| `http://diesel-heater.local/frames.csv` | the same as CSV, for the analysis script | – |
| `http://diesel-heater.local/edges?ms=3000` | raw pulse timing on the wire (histogram + sequence) | – |
| MQTT `diesel_heater_d264/bus` | every valid message and marker as JSON (broken ones as a 10 s summary) | permanent: Home Assistant writes `\\HOMEASSISTANT\share\diesel_heater\bus-YYYY-MM-DD.jsonl` |
| USB console (115200) | every message as it arrives | only while a PC is attached |

## How we know the decoding is right

1. **Clean framing.** Every message must start with the 30 ms sync and consist of 12 ms bit
   cells that add up to whole bytes. Noise or a wrong decoder breaks this immediately. The
   "Bus frames valid" sensor in Home Assistant counts the clean ones (≥ 95 % = decoder right).
2. **Raw timing.** `/edges` shows the pulse widths on the wire. If the framing ever goes
   bad, this shows why (noise, a different code, the controller unplugged).
3. **Request and reply.** The analysis script pairs each 8-bit command with the 16-bit reply
   after it and shows which bytes are constant and which change.
4. **Markers.** You add a marker each time you press a button. The script then shows exactly
   which bytes changed at that moment, and any new commands that appear.
5. **Cross-check with the display.** Values that track the display (setpoint, temperature,
   voltage) pin down both the meaning and the bit convention. Note the display values in markers.

Only when all five agree is the protocol "known". Until then the field map is a hypothesis.
(For heaters that do speak UART, `mode uart` on `/cmd` switches to the 25000 Bd / CRC receiver.)

## Before connecting

1. Heater powered, controller connected. Measure BLUE against BLACK: about 5 V at idle,
   **never above 5.5 V** (if higher: stop, the board is not designed for it).
2. **JP1 open** (no jumper). The ESP cannot drive the bus at all.
3. Connect BLACK first, then BLUE.
4. Open `http://diesel-heater.local/`: "Frames" must start counting within a few seconds and
   "valid" should rise with it (about 4 messages per second).

## Capture session (about 15 minutes)

Add each marker **right after** doing the action. Use the marker box on
`http://diesel-heater.local/`, the Home Assistant marker buttons ("Heater log" tab), or `m <text>` on
the USB console.

The heater is normally run from the **Bluetooth phone app**, which talks to the controller
(or to a BT module on the bus). Doing the steps in the app is fine: press the marker within
a second or two of each tap, and put the values the app shows into the marker text
(room temperature, voltage, fan, setpoint, error code). Those are the reference values
for the reply bytes. If a step can also be done on the controller's own buttons, doing it
once each way shows whether the app adds its own messages to the bus.

| # | Do | Marker text |
|---|---|---|
| 1 | Controller off / standby, wait 1 min | `standby` |
| 2 | Read the display: room temp, setpoint, voltage if shown | e.g. `display room 21 set 20 12.6V` |
| 3 | Setpoint +1, wait 10 s; again +1 | `set +1` (each time) |
| 4 | Setpoint -1 twice | `set -1` |
| 5 | Change mode (thermostat / fixed Hz), if the controller has it | `mode thermostat` / `mode Hz` |
| 6 | Switch the heater ON | `ON` |
| 7 | Mark when the display shows each stage (glow, ignition, running) | `glow`, `ignited`, `running` |
| 8 | In running: change power level / Hz up and down | `power +` / `power -` |
| 9 | Switch OFF, log the whole cool-down until the fan stops | `OFF`, then `fan stopped` |
| 10 | Read the display again | `display ...` |

The ESP's own log holds about 10 minutes. If the Home Assistant file log isn't running yet,
save `http://diesel-heater.local/frames.csv` after step 5 and again at the end (Ctrl+S in the browser).

## Analysis

```
cd firmware
python tools/analyze_bus.py capture.csv              # framing, timing, command/reply byte map
python tools/analyze_bus.py capture.csv --changes    # what changed at each marker
python tools/analyze_bus.py capture.csv --decode     # Afterburner field map vs. display
```

The results go into `docs/protocol.md`, which will describe the frames as measured on this heater.
