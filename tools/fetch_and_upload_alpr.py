#!/usr/bin/env python3
"""
Download DeFlock / OpenStreetMap ALPR POIs, pack them into a sorted,
CRC32-verified binary spatial table (`alpr_pois.bin`), and upload directly
to `/sdcard/alpr_pois.bin` on the ESP32-P4 over UART0 (`SDPUT` @ 921600 baud).
"""
import argparse
import gzip
import json
import os
import struct
import sys
import time
import urllib.request
import zlib

try:
    import serial
except ImportError:
    sys.path.insert(0, r"C:\Users\austin\.platformio\packages\tool-adafruit-nrfutil\site-packages")
    import serial

DEFAULT_URL = "https://data.dontgetflocked.com/cameras.geojson.gz"
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_BIN = os.path.join(SCRIPT_DIR, "alpr_pois.bin")

ALPR_MAGIC = 0x52504C41  # "ALPR"
ALPR_VERSION = 1

BRAND_FLOCK = 1
BRAND_RAVEN = 2
BRAND_MOTOROLA = 3
BRAND_VIGILANT = 4
BRAND_ALPR = 5
BRAND_AXON = 6


def classify_brand(props: dict) -> int:
    text = " ".join(
        str(props.get(k, "") or "")
        for k in ("brand", "manufacturer", "operator", "name", "model", "description")
    ).lower()
    if "raven" in text or "shotspotter" in text or "soundthinking" in text:
        return BRAND_RAVEN
    if "axon" in text or "taser" in text:
        return BRAND_AXON
    if "flock" in text:
        return BRAND_FLOCK
    if "vigilant" in text:
        return BRAND_VIGILANT
    if "motorola" in text or "elsag" in text or "leonardo" in text:
        return BRAND_MOTOROLA
    return BRAND_ALPR


def parse_dir(val) -> int:
    if val is None or val == "":
        return 0xFFFF
    try:
        d = int(round(float(str(val).split(";")[0].split("-")[0])))
        return d % 360
    except Exception:
        return 0xFFFF


def print_blob_summary(label: str, path: str, blob: bytes) -> None:
    magic, version, rec_size, count, _ = struct.unpack("<IHHII", blob[:16])
    if magic != ALPR_MAGIC or version != ALPR_VERSION or rec_size != 12:
        raise ValueError(f"Invalid ALPR binary header in {path}")
    counts = {b: 0 for b in range(1, 7)}
    for i in range(count):
        b = blob[16 + i * 12 + 10]
        counts[b] = counts.get(b, 0) + 1
    print(
        f"{label} {path}: {count} unique POIs ({len(blob) / 1024:.1f} KiB, "
        f"Flock={counts[1]}, Raven={counts[2]}, Moto={counts[3]}, Vig={counts[4]}, Axon={counts[6]}, Other={counts[5]})",
        flush=True,
    )


def download_and_build_bin(url: str, out_bin: str) -> bytes:
    print(f"Downloading {url} ...")
    req = urllib.request.Request(
        url,
        headers={"User-Agent": "Mozilla/5.0", "Accept-Encoding": "gzip, identity"},
    )
    with urllib.request.urlopen(req, timeout=60) as resp:
        raw = resp.read()
        if raw[:2] == b"\x1f\x8b":
            raw = gzip.decompress(raw)
    print(f"Downloaded & decoded {len(raw) / (1024*1024):.2f} MiB JSON")

    doc = json.loads(raw.decode("utf-8", errors="replace"))
    features = doc.get("features", [])
    print(f"GeoJSON features: {len(features)}")

    seen = set()
    recs = []
    for feat in features:
        geom = feat.get("geometry") or {}
        gtype = geom.get("type")
        coords = geom.get("coordinates")
        if not coords:
            continue
        if gtype == "Point":
            lon, lat = float(coords[0]), float(coords[1])
        elif gtype == "MultiPoint" and len(coords) > 0:
            lon, lat = float(coords[0][0]), float(coords[0][1])
        else:
            continue

        if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
            continue

        props = feat.get("properties") or {}
        brand = classify_brand(props)
        dir_deg = parse_dir(props.get("direction"))
        lat_e7 = int(round(lat * 1e7))
        lon_e7 = int(round(lon * 1e7))

        key = (lat_e7, lon_e7, brand)
        if key in seen:
            continue
        seen.add(key)
        recs.append((lat_e7, lon_e7, dir_deg, brand, 0))

    recs.sort(key=lambda r: (r[0], r[1]))
    payload = bytearray()
    pack_rec = struct.Struct("<iiHBB").pack
    for r in recs:
        payload.extend(pack_rec(*r))

    payload_crc = zlib.crc32(payload) & 0xFFFFFFFF
    hdr = struct.pack("<IHHII", ALPR_MAGIC, ALPR_VERSION, 12, len(recs), payload_crc)
    blob = bytes(hdr) + bytes(payload)

    with open(out_bin, "wb") as f:
        f.write(blob)

    print_blob_summary("Built", out_bin, blob)
    return blob


def upload_over_serial(port: str, blob: bytes) -> None:
    full_crc = zlib.crc32(blob) & 0xFFFFFFFF
    total = len(blob)

    ser = serial.Serial()
    ser.port = port
    ser.baudrate = 115200
    ser.timeout = 0.2
    ser.dtr = False
    ser.rts = False
    ser.open()

    try:
        time.sleep(0.3)
        ser.reset_input_buffer()

        boot_ok = False
        t_boot = time.time()
        next_probe = 0.0
        while time.time() - t_boot < 12.0:
            if time.time() >= next_probe:
                ser.write(b"\nSDSTAT\n")
                ser.flush()
                next_probe = time.time() + 0.6
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if "SDSTAT," in line:
                print("Device ready:", line, flush=True)
                boot_ok = True
                break
        if not boot_ok:
            raise TimeoutError("Timed out waiting for device SDSTAT readiness")

        ser.reset_input_buffer()
        cmd = f"\nSDPUT,{total},{full_crc:08X}\n".encode("ascii")
        print(f"Sending SDPUT ({total} bytes, crc=0x{full_crc:08X}) to {port}...", flush=True)
        ser.write(cmd)
        ser.flush()

        ready = False
        t0 = time.time()
        while time.time() - t0 < 5.0:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if line:
                if "SDPUT_READY,921600" in line:
                    ready = True
                    break
                if line.startswith("SDPUT_ERR"):
                    raise RuntimeError(f"Device rejected SDPUT: {line}")
        if not ready:
            raise TimeoutError("Timed out waiting for SDPUT_READY,921600")

        ser.baudrate = 921600
        time.sleep(0.08)
        ser.reset_input_buffer()

        chunk_sz = 4096
        offset = 0
        t_start = time.time()
        last_pct = -1
        while offset < total:
            chunk = blob[offset : offset + chunk_sz]
            ccrc = zlib.crc32(chunk) & 0xFFFFFFFF
            frame = b"\x5A\xA5" + struct.pack("<H", len(chunk)) + chunk + struct.pack("<I", ccrc)

            ack_ok = False
            for attempt in range(6):
                ser.write(frame)
                ser.flush()
                deadline = time.time() + 2.5
                while time.time() < deadline:
                    resp = ser.readline().decode("utf-8", errors="replace").strip()
                    if resp == "K":
                        ack_ok = True
                        break
                    if resp == "R":
                        break
                if ack_ok:
                    break
                print(f"  chunk @ {offset} retry {attempt + 1}", flush=True)
                ser.reset_input_buffer()

            if not ack_ok:
                raise RuntimeError(f"Failed to upload chunk at offset {offset}")

            offset += len(chunk)
            pct = int(offset * 100 / total)
            if pct >= last_pct + 10 or offset == total:
                elapsed = max(0.01, time.time() - t_start)
                print(f"  {pct:3d}% ({offset}/{total} bytes, {offset/elapsed/1024:.1f} KB/s)", flush=True)
                last_pct = pct

        # Wait for SDPUT_OK,<count>
        ok_line = None
        t_fin = time.time()
        while time.time() - t_fin < 10.0:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if line.startswith("SDPUT_OK"):
                ok_line = line
                break
            if line.startswith("SDPUT_ERR"):
                raise RuntimeError(f"Device error after upload: {line}")
        if not ok_line:
            raise TimeoutError("Timed out waiting for SDPUT_OK")
        print("Upload result:", ok_line, flush=True)

        time.sleep(0.15)
        ser.baudrate = 115200
        ser.reset_input_buffer()
        ser.write(b"\nSDSTAT\n")
        ser.flush()
        stat_line = None
        t_st = time.time()
        while time.time() - t_st < 3.0:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if "SDSTAT," in line:
                stat_line = line
                print("Verified on device:", line, flush=True)
                break
        if not stat_line or "SD=1" not in stat_line or "POIS=0," in stat_line:
            raise RuntimeError(f"Post-upload SDSTAT check failed: {stat_line!r}")
    finally:
        ser.close()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default=DEFAULT_URL)
    ap.add_argument("--out", default=DEFAULT_BIN)
    ap.add_argument("--port", default="COM9")
    ap.add_argument("--reuse-bin", action="store_true")
    args = ap.parse_args()

    if args.reuse_bin and os.path.exists(args.out):
        with open(args.out, "rb") as f:
            blob = f.read()
        print_blob_summary("Reusing", args.out, blob)
    else:
        blob = download_and_build_bin(args.url, args.out)

    upload_over_serial(args.port, blob)


if __name__ == "__main__":
    main()
