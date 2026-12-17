# Heater bus protocol (as measured on this Vevor heater)

Status: **physical layer and framing confirmed; meaning of the values not yet known.**
Measured 2026-12-17 on the BLUE wire (ESP listening through the BSS138, JP1 open).

## Not the Afterburner protocol

The common "blue wire" protocol (UART 25000 Bd, 24-byte frames starting 0x76 0x16,
CRC-16/MODBUS) does **not** apply. At 25000 Bd the line decodes only as single 0x00
bytes with framing errors, and no frame has a valid CRC.

## Physical layer: pulse-length code

Pulse timing from `http://192.168.50.225/edges` (3 s and 10 s captures):

| Element | LOW | HIGH |
|---|---|---|
| Sync (start of message) | 30.0 ms | – |
| Bit cell, one value | 4.0 ms | 8.0 ms |
| Bit cell, other value | 8.0 ms | 4.0 ms |
| End of message | – | 1.1–4 ms, then the next sync |
| Pause between cycles | – | 300 ms |

- After the sync, each bit is a 12 ms cell: HIGH first, then LOW.
- The firmware counts **HIGH 8 ms + LOW 4 ms as 1** and HIGH 4 ms + LOW 8 ms as 0, most significant bit first. Both conventions are a guess; the inverted reading is equally possible until a known value (setpoint, voltage) confirms it.
- The idle line is HIGH.
- Edges carry short bounces (6–7 µs spikes right at transitions). The decoder adds any width below 200 µs to the previous level.
- Timing is very stable: ±30 µs on 4/8 ms halves.

## Framing

The bus repeats one cycle about every 1.0 s:

```
B6        (8 bits)
20 0D     (16 bits)
BE        (8 bits)
90 xx     (16 bits)   xx varied 0xC5 .. 0xB6 while the heater sat idle and cooled
[300 ms idle]
```

Reading so far: 8-bit messages are commands, presumably from the controller, and 16-bit messages are the replies from the heater.
- The timing can't show who drives which message: both sides share the wire.
- A capture with only the controller connected, or only the heater, would prove it.

Of 348 messages, 344 decoded with clean framing. The 4 broken ones were cut off at boot.

## Still unknown

What the 8-bit commands mean, and what each reply field holds (state, temperatures, voltage, setpoint, errors).
These come from the capture session in `protocol-capture.md`. The things to look for:
- which values change at each marker;
- which values match the controller's display;
- new commands appearing when buttons are pressed (ON, setpoint, mode).

Analyse with `tools/analyze_bus.py <log> --changes` and `--decode`.
