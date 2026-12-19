"""Analyse a heater bus capture and check the protocol hypothesis.

Input: the ESP's CSV log (http://<esp>/frames.csv) or the JSON-lines log that
Home Assistant writes from MQTT topic diesel_heater_<id>/bus. Lines may carry a
prefix (e.g. a timestamp) before the JSON object.

    python tools/analyze_bus.py capture.csv            # summary + per-byte analysis
    python tools/analyze_bus.py capture.jsonl --changes  # every frame where a byte changed
    python tools/analyze_bus.py capture.jsonl --decode   # Afterburner-style decode (hypothesis)

What it checks, so we know the protocol is right before writing a decoder:
1. Framing: frame lengths, how many frames pass CRC-16/MODBUS (and in which byte order).
   If the baud rate or framing were wrong, CRCs would fail.
2. Pairing: request -> reply timing (gap between frames) and which frame comes first.
3. Fields: for each frame type, which byte positions are constant and which change,
   and what changed around each marker the user placed ("heater ON", "setpoint +1").
4. Hypothesis: decodes the frames as described by the Afterburner project, so the
   numbers can be compared with what the controller's display showed.
"""
import argparse
import csv
import datetime as dt
import json
import math
import pathlib
import statistics
import sys
from collections import Counter, defaultdict


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


assert crc16_modbus(b"123456789") == 0x4B37, "CRC self-test failed"


def crc_state(f: bytes) -> str:
    if len(f) < 4:
        return "-"
    c = crc16_modbus(f[:-2])
    if f[-2] == c >> 8 and f[-1] == c & 0xFF:
        return "ok"
    if f[-2] == c & 0xFF and f[-1] == c >> 8:
        return "ok-le"
    return "bad"


def load(path: pathlib.Path):
    """Returns a list of dicts: t (epoch ms), gap_us, data (bytes) or mark (str)."""
    rows = []
    text = path.read_text(encoding="utf-8", errors="replace")
    if path.suffix.lower() == ".csv":
        for r in csv.DictReader(text.splitlines()):
            t = int(r["epoch_ms"] or 0) or int(r["uptime_ms"])
            if r["len"] in ("", "0"):
                rows.append({"t": t, "mark": r["note"]})
            else:
                rows.append({"t": t, "gap_us": int(r["gap_us"]), "data": bytes.fromhex(r["hex"]),
                             "crc": int(r["crc"] or -1), "bits": int(r.get("bits") or 0)})
    else:
        for line in text.splitlines():
            i = line.find("{")
            if i < 0:
                continue
            try:
                j = json.loads(line[i:])
            except json.JSONDecodeError:
                continue
            if "note" in j:
                continue  # test lines injected by hand, not from the ESP
            t = j.get("t") or 0
            if not t and "ha" in j:  # ESP clock not set yet (just after boot): use HA's receive time
                t = int(dt.datetime.fromisoformat(j["ha"]).timestamp() * 1000)
            t = t or j.get("up_ms", 0)
            if "mark" in j:
                rows.append({"t": t, "mark": j["mark"]})
            elif "hex" in j:
                rows.append({"t": t, "gap_us": j.get("gap_us", 0), "data": bytes.fromhex(j["hex"]),
                             "crc": j.get("crc", -1), "bits": j.get("bits", 0)})
    # Role by timing: a frame right after another (< 200 ms) is the reply ("B"),
    # a frame after a pause starts a new exchange ("A", presumably the controller).
    # Pulse-code frames (firmware 0.6+): 8-bit frames are commands ("A"), longer
    # frames are replies ("B") to the command before them.
    prev_role, last_cmd = None, "?"
    for r in rows:
        if "data" not in r:
            continue
        if r.get("bits"):
            r["role"] = "A" if r["bits"] == 8 else "B"
            if r["role"] == "A":
                last_cmd = r["data"].hex().upper()
            r["after"] = last_cmd
        else:
            r["role"] = "B" if prev_role == "A" and r.get("gap_us", 10**9) < 200_000 else "A"
        prev_role = r["role"]
    return rows


def crc_len(r):
    """Trailing CRC bytes: 2 for UART frames, none for pulse-code frames."""
    return 0 if r.get("bits") else 2


def ts(t):
    if t > 1_600_000_000_000:
        return dt.datetime.fromtimestamp(t / 1000).strftime("%H:%M:%S.%f")[:-3]
    return f"t+{t / 1000:.3f}s"


def ftype(r) -> str:
    """Frame type key: role (A = first, B = reply) + length + first two bytes (header)."""
    f = r["data"]
    if r.get("bits"):
        if r["role"] == "A":
            return f"A cmd {f.hex().upper()}"
        return f"B {r['bits']}b after {r.get('after', '?')}"
    return f"{r.get('role', '?')} {len(f)}B {f[:2].hex(' ').upper()}"


def summary(rows):
    frames = [r for r in rows if "data" in r]
    marks = [r for r in rows if "mark" in r]
    print(f"Entries: {len(rows)}  frames: {len(frames)}  markers: {len(marks)}")
    if not frames:
        print("No frames: the bus was silent or not connected.")
        return
    print("\n1) Framing")
    pulse = [r for r in frames if r.get("bits")]
    if pulse:
        for b, n in sorted(Counter(r["bits"] for r in pulse).items()):
            print(f"   pulse code {b:3d} bits: {n} frames")
        ok = sum(1 for r in pulse if r.get("crc") == 1)
        print(f"   clean framing (12 ms cells, whole bytes): {ok} of {len(pulse)} ({100 * ok / len(pulse):.1f} %)")
        print("   -> pulse code decoded reliably" if ok >= 0.95 * len(pulse) else
              "   -> many broken frames: check the wiring / noise (see /edges on the ESP)")
        frames = [r for r in frames if not r.get("bits")]
        if not frames:
            summary_pairs(pulse)
            return
    for ln, n in sorted(Counter(len(r["data"]) for r in frames).items()):
        print(f"   length {ln:3d}: {n} frames")
    crc = Counter(crc_state(r["data"]) for r in frames)
    total = len(frames)
    print("   CRC-16/MODBUS: " + ", ".join(f"{k} {v} ({100 * v / total:.0f} %)" for k, v in crc.most_common()))
    if crc.get("ok", 0) + crc.get("ok-le", 0) >= 0.95 * total:
        print("   -> framing and baud rate confirmed (CRC matches on >= 95 % of frames)")
    else:
        print("   -> CRC does NOT match on most frames: wrong baud rate, wrong frame splitting,")
        print("      or a different checksum. Check the 'Bus baud rate' sensor and the gaps below.")

    summary_pairs(frames)


def summary_pairs(frames):
    print("\n2) Timing and pairing")
    gaps = [r["gap_us"] / 1000 for r in frames if r.get("gap_us")]
    if gaps:
        short = [g for g in gaps if g < 200]
        long_ = [g for g in gaps if g >= 200]
        if short:
            print(f"   short gaps (< 200 ms, reply after request): median {statistics.median(short):.1f} ms, n={len(short)}")
        if long_:
            print(f"   long gaps (cycle): median {statistics.median(long_):.0f} ms, n={len(long_)}")
    order = Counter()
    prev = None
    for r in frames:
        if prev is not None and r.get("gap_us", 10**9) < 200_000:
            order[(ftype(prev), ftype(r))] += 1
        prev = r
    for (a, b), n in order.most_common(4):
        print(f"   pair seen {n}x:  [{a}]  ->  [{b}]   (A = request, presumably the controller)")

    print("\n3) Byte positions per frame type (const = never changes)")
    by_type = defaultdict(list)
    for r in frames:
        by_type[ftype(r)].append(r["data"])
    for k, fs in sorted(by_type.items(), key=lambda kv: -len(kv[1])):
        if len(fs) < 3:
            continue
        print(f"   type [{k}]  {len(fs)} frames")
        ln = len(fs[0])
        for i in range(ln):
            vals = Counter(f[i] for f in fs if len(f) == ln)
            pulse_type = k.startswith("A cmd") or " b after " in f" {k} " or "b after" in k
            note = "  (CRC)" if not pulse_type and i >= ln - 2 else ""
            if len(vals) == 1:
                print(f"     [{i:2d}] const 0x{next(iter(vals)):02X} ({next(iter(vals))}){note}")
            else:
                lo, hi = min(vals), max(vals)
                print(f"     [{i:2d}] varies: {len(vals)} values, {lo}..{hi}  most common "
                      + ", ".join(f"0x{v:02X}" for v, _ in vals.most_common(4)) + note)


def changes(rows):
    """Print every frame whose bytes (without CRC) differ from the previous frame of its type."""
    last = {}
    for r in rows:
        if "mark" in r:
            print(f"{ts(r['t'])}  ==== MARK: {r['mark']} ====")
            continue
        f = r["data"]
        k = ftype(r)
        prev = last.get(k)
        last[k] = f
        c = crc_len(r)
        body = f[:-c] if c and len(f) > c else f
        if prev is not None and (prev[:-c] if c else prev) == body:
            continue
        cells = []
        for i, b in enumerate(f):
            changed = prev is not None and i < len(prev) and prev[i] != b and i < len(f) - c
            cells.append(f"[{b:02X}]" if changed else f" {b:02X} ")
        print(f"{ts(r['t'])}  {k:16s} " + "".join(cells))


# ---- Afterburner hypothesis (github.com/rayjamesdev/Afterburner, "blue wire" protocol) ----
RUN_STATES = {0: "off", 1: "start ack", 2: "glow pre-heat", 3: "ignition failed", 4: "ignited",
              5: "running", 6: "stop ack", 7: "stopping", 8: "cooldown"}


def u16(f, i):
    return (f[i] << 8) | f[i + 1]


# Pulse-code meanings, confirmed by the marked capture of 2026-12-19 (docs/protocol.md)
PULSE_CMDS = {0xB6: "poll", 0xBE: "temp?", 0xBD: "volts?", 0xB2: "POWER", 0xB3: "UP",
              0xB4: "DOWN", 0xB8: "FAN-ONLY", 0x93: "manual?"}
STATUS = {0x200: "standby", 0x204: "start req", 0x284: "start fan", 0x294: "glow",
          0x2D4: "glow+fuel", 0x2C4: "running", 0x24C: "stop", 0x2CC: "stop, pump off",
          0x29C: "stop, glow burn-off", 0x28C: "cooling", 0x208: "fan-only req", 0x288: "fan-only"}


def reply_text(v):
    kind = v >> 12
    if kind == 0x9:
        raw = v & 0x3FF
        if 0 < raw < 1023:
            t = 4055.85 / (math.log(1023 / raw - 1) + 12.0813) - 273.15
            return f"case {t:.0f} C"
    if kind == 0xA:
        return f"{v & 0xFF} V"
    if kind == 0x3:
        return f"FAULT {v & 0xFF}"
    if kind == 0x2:
        name = STATUS.get(v >> 4, "status")
        low = v & 0xF
        if name == "standby":
            return f"standby {low} V"
        if name == "running" and low != 6:
            return f"running level {low + 1}"
        return name
    return ""


def decode_pulse(rows):
    """One line per bus cycle: each command with its reply, replies also as numbers."""
    print("Pulse-code cycles: command -> reply (meaning per docs/protocol.md)")
    line, t0 = [], None
    def flush():
        if line:
            print(f"{ts(t0)}  " + "   ".join(line))
    for r in rows:
        if "mark" in r:
            flush(); line.clear()
            print(f"{ts(r['t'])}  ==== MARK: {r['mark']} ====")
            continue
        if not r.get("bits"):
            continue
        f = r["data"]
        bad = "" if r.get("crc") == 1 else "!"
        if r["role"] == "A":
            if r.get("gap_us", 0) > 100_000:
                flush(); line.clear(); t0 = r["t"]
            if t0 is None:
                t0 = r["t"]
            name = PULSE_CMDS.get(f[0], "")
            line.append(f"{f.hex().upper()}{bad}" + (f" {name}" if name not in ("", "poll", "temp?", "volts?") else ""))
        else:
            meaning = reply_text(int.from_bytes(f, "big")) if len(f) == 2 else ""
            line[-1:] = [(line[-1] if line else "?") + f" -> {f.hex().upper()}{bad}" + (f" ({meaning})" if meaning else "")]
    flush()


def decode(rows):
    if any(r.get("bits") for r in rows if "data" in r):
        decode_pulse(rows)
        return
    print("Decode per Afterburner (HYPOTHESIS: compare with the controller display)")
    for r in rows:
        if "mark" in r:
            print(f"{ts(r['t'])}  ==== MARK: {r['mark']} ====")
            continue
        f = r["data"]
        if len(f) != 24 or f[0] != 0x76:
            continue
        if r.get("role") == "A":
            print(f"{ts(r['t'])}  CTRL  cmd 0x{f[2]:02X}  room {f[3]} C  set {f[4]} C  "
                  f"pump {f[5] / 10:.1f}-{f[6] / 10:.1f} Hz  fan {u16(f, 7)}-{u16(f, 9)} rpm  "
                  f"Vsys {f[11] / 10:.1f}?  mode 0x{f[13]:02X}  limits {f[14]}-{f[15]} C")
        else:
            print(f"{ts(r['t'])}  HTR   state {f[2]} ({RUN_STATES.get(f[2], '?')})  on {f[3]}  "
                  f"supply {u16(f, 4) / 10:.1f} V  fan {u16(f, 6)} rpm  fanV {u16(f, 8) / 10:.1f}  "
                  f"exch {u16(f, 10)} C  glow {u16(f, 12) / 10:.1f} V {u16(f, 14) / 100:.2f} A  "
                  f"pump {f[16] / 10:.1f} Hz  err {f[17]}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file", type=pathlib.Path)
    ap.add_argument("--changes", action="store_true", help="list frames where any byte changed")
    ap.add_argument("--decode", action="store_true", help="decode with the Afterburner hypothesis")
    a = ap.parse_args()
    rows = load(a.file)
    if a.changes:
        changes(rows)
    elif a.decode:
        decode(rows)
    else:
        summary(rows)


if __name__ == "__main__":
    sys.exit(main())
