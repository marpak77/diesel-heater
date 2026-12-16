# Capturing the heater bus (Phase 1)

Goal: record the traffic between the Vevor heater and its 5-button controller, and prove
we understand it before the ESP ever sends anything (Phase 2).

The ESP (firmware 0.4+) does this by itself, without a PC:

| Where | What | How long |
|---|---|---|
| ESP RAM | last ~1200 frames and markers | about 10 min of traffic; lost on reboot |
| `http://192.168.50.225/frames` | that log as text (`?n=50` for the last 50) | – |
| `http://192.168.50.225/frames.csv` | the same as CSV, for the analysis script | – |
| MQTT `diesel_heater_d264/bus` | every frame and marker as JSON | permanent once Home Assistant writes it to a file |
| USB console (115200) | every frame as it arrives | only while a PC is attached |

## How we know the decoding is right

1. **CRC check.** Every frame is checked against CRC-16/MODBUS, the checksum the Afterburner
   project documents for these heaters. If at least 95 % of frames pass, the baud rate, the
   framing and the frame boundaries are all correct: a wrong baud rate never produces valid CRCs.
   The "Bus frames CRC ok" sensor in Home Assistant counts them.
2. **Automatic baud check.** If traffic arrives but no frame passes CRC, the ESP measures the
   bit time on the wire and switches to the measured baud rate by itself. A marker in the log
   says what it measured. The "Bus baud rate" sensor shows the rate in use.
3. **Request and reply.** The analysis script pairs each request with its reply by timing and
   shows which bytes are constant and which change.
4. **Markers.** You add a marker each time you press a button. The script then shows exactly
   which bytes changed at that moment.
5. **Cross-check with the display.** The script decodes the frames with the Afterburner field
   map (supply voltage, setpoint, room temperature, run state). Those numbers must match what
   the controller's display shows. Note the display values in markers.

Only when all five agree is the protocol "known". Until then the field map is a hypothesis.

## Before connecting

1. Heater powered, controller connected. Measure BLUE against BLACK: about 5 V at idle,
   **never above 5.5 V** (if higher: stop, the board is not designed for it).
2. **JP1 open** (no jumper). The ESP cannot drive the bus at all.
3. Connect BLACK first, then BLUE.
4. Open `http://192.168.50.225/`: "Frames" must start counting within a few seconds and
   "CRC ok" should rise with it.

## Capture session (about 15 minutes)

Add each marker **right after** doing the action. Use the marker box on
`http://192.168.50.225/`, the Home Assistant marker buttons (once set up), or `m <text>` on
the USB console.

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
save `http://192.168.50.225/frames.csv` after step 5 and again at the end (Ctrl+S in the browser).

## Analysis

```
cd firmware
python tools/analyze_bus.py capture.csv              # framing, CRC, timing, byte map
python tools/analyze_bus.py capture.csv --changes    # what changed at each marker
python tools/analyze_bus.py capture.csv --decode     # Afterburner field map vs. display
```

The results go into `docs/protocol.md`, which will describe the frames as measured on this heater.
