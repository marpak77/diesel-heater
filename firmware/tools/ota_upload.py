"""Upload firmware to the ESP over Wi-Fi (the /update page), no USB needed.

Usage (from the firmware folder, after building):
    python tools/ota_upload.py [host] [firmware.bin]

Defaults: host = OTA_HOST in include/secrets.h (else diesel-heater.local), .pio/build/supermini/firmware.bin.
The login is the MQTT user/password from include/secrets.h (never printed).
"""
import base64
import pathlib
import re
import sys
import time
import urllib.request
import uuid

HERE = pathlib.Path(__file__).resolve().parent.parent
binfile = pathlib.Path(sys.argv[2]) if len(sys.argv) > 2 else HERE / ".pio/build/supermini/firmware.bin"

secrets = (HERE / "include/secrets.h").read_text(encoding="utf-8")


def define(name):
    m = re.search(r'^\s*#define\s+' + name + r'\s+"([^"]*)"', secrets, re.M)
    return m.group(1) if m else ""


host = sys.argv[1] if len(sys.argv) > 1 else define("OTA_HOST") or "diesel-heater.local"
user, password = define("MQTT_USER"), define("MQTT_PASS")
data = binfile.read_bytes()
auth = "Basic " + base64.b64encode(f"{user}:{password}".encode()).decode()

# Wake the ESP's radio first: any web request turns modem sleep off for 10 minutes.
urllib.request.urlopen(urllib.request.Request(f"http://{host}/json"), timeout=20).read()

boundary = uuid.uuid4().hex
body = (
    f"--{boundary}\r\nContent-Disposition: form-data; name=\"update\"; filename=\"firmware.bin\"\r\n"
    f"Content-Type: application/octet-stream\r\n\r\n".encode()
    + data
    + f"\r\n--{boundary}--\r\n".encode()
)
req = urllib.request.Request(
    f"http://{host}/update",
    data=body,
    headers={
        "Content-Type": f"multipart/form-data; boundary={boundary}",
        "Authorization": auth,
        "Origin": f"http://{host}",  # the ESP's CSRF check wants Origin == http://<Host>
    },
)
print(f"Uploading {binfile.name} ({len(data)} bytes) to {host} ...")
t0 = time.time()
with urllib.request.urlopen(req, timeout=180) as r:
    answer = r.read().decode(errors="replace")
print(f"HTTP {r.status} in {time.time() - t0:.1f} s: {re.sub('<[^>]+>', ' ', answer).strip()[:120]}")
