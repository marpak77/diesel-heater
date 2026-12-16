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
                rows.append({"t": t, "gap_us": int(r["gap_us"]), "data": bytes.fromhex(r["hex"])})
    else:
        for line in text.splitlines():
            i = line.find("{")
            if i < 0:
                continue
            try:
                j = json.loads(line[i:])
            except json.JSONDecodeError:
                continue
            t = j.get("t") or j.get("up_ms", 0)
            if "mark" in j:
                rows.append({"t": t, "mark": j["mark"]})
            elif "hex" in j:
                rows.append({"t": t, "gap_us": j.get("gap_us", 0), "data": bytes.fromhex(j["hex"])})
    # Role by timing: a frame right after another (< 200 ms) is the reply ("B"),
    # a frame after a pause starts a new exchange ("A", presumably the controller).
    prev_role = None
    for r in rows:
        if "data" not in r:
            continue
        r["role"] = "B" if prev_role == "A" and r.get("gap_us", 10**9) < 200_000 else "A"
        prev_role = r["role"]
    return rows


def ts(t):
    if t > 1_600_000_000_000:
        return dt.datetime.fromtimestamp(t / 1000).strftime("%H:%M:%S.%f")[:-3]
    return f"t+{t / 1000:.3f}s"


def ftype(r) -> str:
    """Frame type key: role (A = first, B = reply) + length + first two bytes (header)."""
    f = r["data"]
    return f"{r.get('role', '?')} {len(f)}B {f[:2].hex(' ').upper()}"


def summary(rows):
    frames = [r for r in rows if "data" in r]
    marks = [r for r in rows if "mark" in r]
    print(f"Entries: {len(rows)}  frames: {len(frames)}  markers: {len(marks)}")
    if not frames:
        print("No frames: the bus was silent or not connected.")
        return
    print("\n1) Framing")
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
            note = "  (CRC)" if i >= ln - 2 else ""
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
        body = f[:-2] if len(f) > 2 else f
        if prev is not None and prev[:-2] == body:
            continue
        cells = []
        for i, b in enumerate(f):
            changed = prev is not None and i < len(prev) and prev[i] != b and i < len(f) - 2
            cells.append(f"[{b:02X}]" if changed else f" {b:02X} ")
        print(f"{ts(r['t'])}  {k:12s} " + "".join(cells))


# ---- Afterburner hypothesis (github.com/rayjamesdev/Afterburner, "blue wire" protocol) ----
RUN_STATES = {0: "off", 1: "start ack", 2: "glow pre-heat", 3: "ignition failed", 4: "ignited",
              5: "running", 6: "stop ack", 7: "stopping", 8: "cooldown"}


def u16(f, i):
    return (f[i] << 8) | f[i + 1]


def decode(rows):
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
