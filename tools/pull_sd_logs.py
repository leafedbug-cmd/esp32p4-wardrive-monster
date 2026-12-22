#!/usr/bin/env python3
"""
Pull all CSV/JSON logs off the ESP32-P4 microSD card over UART0 (SDLS / SDGET
at 921600 baud with CRC32-checked chunks) and run a forensic analysis checking
for stalls, cap saturation, GPS drops, surveillance OUI/SSID hits, and ALPR POI
proximity matches against tools/alpr_pois.bin.
"""
import argparse
import bisect
import csv
import math
import os
import re
import struct
import sys
import time
import zlib

try:
    import serial
except ImportError:
    sys.path.insert(0, r"C:\Users\austin\.platformio\packages\tool-adafruit-nrfutil\site-packages")
    import serial

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(SCRIPT_DIR)
DEFAULT_ALPR_BIN = os.path.join(REPO_DIR, "tools", "alpr_pois.bin")
OUI_C_PATH = os.path.join(REPO_DIR, "main", "oui.c")

UPLOAD_BAUD = 921600
ALPR_MAGIC = 0x52504C41
BRAND_NAMES = {
    1: "FLOCK ALPR",
    2: "RAVEN SENSOR",
    3: "MOTOROLA ALPR",
    4: "VIGILANT ALPR",
    5: "ALPR CAM",
}

SURV_NAME_RULES = [
    ("RAVEN", ("raven", "shotspotter", "soundthinking")),
    ("FLOCK", ("flock", "penguin", "fs ext battery")),
    ("AXON", ("axon", "taser", "bwcdevice", "signal sidearm")),
    ("FLEET", (
        "watchguard", "vigilant", "elsag", "cradlepoint", "verkada",
        "sierra wireless", "airlink", "mp70", "xr80", "xr90", "getac",
        "whelen", "fedsig", "federal signal", "rocketiot", "firstnet",
        "police", "sheriff", "patrol", "cruiser", "ambulance", "paramedic",
        "firedept", "fire-dept", "ems-", "medic-", "axon fleet",
        "motorola m500", "in-car",
    )),
]

SURV_VENDOR_MAP = {
    "Flock Safety": "FLOCK",
    "Flock Falcon": "FLOCK",
    "Axon Ent.": "AXON",
    "WatchGuard": "FLEET",
    "Cradlepoint": "FLEET",
    "Verkada": "FLEET",
    "Sierra Wireless": "FLEET",
}


def load_oui_table(path: str) -> dict:
    ouis = {}
    if not os.path.exists(path):
        return ouis
    pat = re.compile(r"\{\s*0x([0-9A-Fa-f]+)\s*,\s*\"([^\"]+)\"\s*\}")
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            m = pat.search(line)
            if m:
                ouis[int(m.group(1), 16)] = m.group(2)
    return ouis


def classify_row_surv(mac: str, name: str, typ: str, ouis: dict):
    nl = (name or "").lower()
    for cat, needles in SURV_NAME_RULES:
        if any(nd in nl for nd in needles):
            return cat, f"name:{name}"
    parts = mac.replace("-", ":").split(":")
    if len(parts) >= 3:
        try:
            p24 = (int(parts[0], 16) << 16) | (int(parts[1], 16) << 8) | int(parts[2], 16)
            ven = ouis.get(p24)
            if ven in SURV_VENDOR_MAP:
                if ven == "Flock Falcon" and typ.upper() == "BLE":
                    return None, None
                return SURV_VENDOR_MAP[ven], f"oui:{ven}"
        except ValueError:
            pass
    return None, None


def load_alpr_pois(path: str):
    if not os.path.exists(path):
        return [], []
    with open(path, "rb") as f:
        blob = f.read()
    if len(blob) < 16:
        return [], []
    magic, ver, rsz, count, _ = struct.unpack_from("<IHHII", blob, 0)
    if magic != ALPR_MAGIC or ver != 1 or rsz != 12:
        return [], []
    lats = []
    recs = []
    for i in range(count):
        lat_e7, lon_e7, dir_deg, brand, flags = struct.unpack_from("<iiHBB", blob, 16 + i * 12)
        lats.append(lat_e7)
        recs.append((lat_e7, lon_e7, dir_deg, brand))
    return lats, recs


def nearest_poi(lat: float, lon: float, lats: list, recs: list, max_m: float = 400.0):
    if not lats:
        return None
    tlat = int(round(lat * 1e7))
    tlon = int(round(lon * 1e7))
    min_lat = tlat - 90000
    max_lat = tlat + 90000
    lo = bisect.bisect_left(lats, min_lat)
    cos_lat = math.cos(lat * math.pi / 180.0)
    best_d2 = max_m * max_m
    best = None
    for i in range(lo, len(lats)):
        plat = lats[i]
        if plat > max_lat:
            break
        _, plon, dir_deg, brand = recs[i]
        dy = (plat - tlat) * 0.01113195
        dx = (plon - tlon) * 0.01113195 * cos_lat
        d2 = dx * dx + dy * dy
        if d2 < best_d2:
            best_d2 = d2
            best = (i, math.sqrt(d2), brand, dir_deg, plat / 1e7, plon / 1e7)
    return best


def read_exact(ser, n: int, timeout_s: float) -> bytes:
    buf = bytearray()
    deadline = time.time() + timeout_s
    while len(buf) < n and time.time() < deadline:
        chunk = ser.read(n - len(buf))
        if chunk:
            buf.extend(chunk)
    return bytes(buf)


def wait_for_sdstat(ser, timeout_s: float = 10.0) -> str:
    ser.reset_input_buffer()
    deadline = time.time() + timeout_s
    next_probe = 0.0
    while time.time() < deadline:
        if time.time() >= next_probe:
            ser.write(b"\nSDSTAT\n")
            ser.flush()
            next_probe = time.time() + 0.6
        line = ser.readline().decode("utf-8", errors="replace").strip()
        if "SDSTAT," in line:
            return line
    raise TimeoutError("Timed out waiting for SDSTAT")


def sdls(ser) -> list:
    ser.reset_input_buffer()
    ser.write(b"\nSDLS\n")
    ser.flush()
    files = []
    in_list = False
    deadline = time.time() + 10.0
    while time.time() < deadline:
        line = ser.readline().decode("utf-8", errors="replace").strip()
        if not line:
            continue
        if line == "SDLS_BEGIN":
            in_list = True
            continue
        if line == "SDLS_END":
            return files
        if line.startswith("SDLS_ERR"):
            raise RuntimeError(f"SDLS failed: {line}")
        if in_list and line.startswith("F,"):
            parts = line.split(",")
            if len(parts) >= 3:
                name = ",".join(parts[1:-1])
                try:
                    sz = int(parts[-1])
                except ValueError:
                    sz = 0
                files.append((name, sz))
    raise TimeoutError("Timed out waiting for SDLS_END")


def sdget(ser, fname: str, out_path: str) -> int:
    ser.reset_input_buffer()
    ser.write(f"\nSDGET,{fname}\n".encode("ascii"))
    ser.flush()

    total = None
    ready_baud = UPLOAD_BAUD
    deadline = time.time() + 8.0
    while time.time() < deadline:
        line = ser.readline().decode("utf-8", errors="replace").strip()
        if not line:
            continue
        if line.startswith("SDGET_READY,"):
            parts = line.split(",")
            total = int(parts[1])
            if len(parts) >= 3:
                try:
                    ready_baud = int(parts[2])
                except ValueError:
                    ready_baud = UPLOAD_BAUD
            break
        if line.startswith("SDGET_ERR"):
            raise RuntimeError(f"SDGET {fname} rejected: {line}")
    if total is None:
        raise TimeoutError(f"Timed out waiting for SDGET_READY for {fname}")

    if total == 0:
        ok_line = None
        fin_deadline = time.time() + 3.0
        while time.time() < fin_deadline:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if line.startswith("SDGET_OK,"):
                ok_line = line
                break
        if not ok_line:
            raise TimeoutError(f"Missing SDGET_OK for 0-byte {fname}")
        with open(out_path, "wb") as f:
            pass
        print(f"  saved {fname}: 0 bytes (empty)", flush=True)
        return 0

    data = bytearray()
    full_crc = 0
    ser.baudrate = ready_baud
    time.sleep(0.08)
    ser.reset_input_buffer()
    t_start = time.time()
    try:
        while len(data) < total:
            # Find sync 0x5A 0xA5
            synced = False
            sync_deadline = time.time() + 6.0
            prev = None
            while time.time() < sync_deadline:
                b = read_exact(ser, 1, 0.5)
                if not b:
                    continue
                cur = b[0]
                if prev == 0x5A and cur == 0xA5:
                    synced = True
                    break
                prev = cur
            if not synced:
                raise TimeoutError(f"Sync timeout at {len(data)}/{total} for {fname}")

            len_b = read_exact(ser, 2, 2.0)
            if len(len_b) != 2:
                ser.write(b"R")
                ser.flush()
                continue
            clen = struct.unpack("<H", len_b)[0]
            if clen == 0 or clen > 4096 or len(data) + clen > total:
                ser.write(b"R")
                ser.flush()
                continue

            chunk = read_exact(ser, clen, 3.0)
            crc_b = read_exact(ser, 4, 2.0)
            if len(chunk) != clen or len(crc_b) != 4:
                ser.write(b"R")
                ser.flush()
                continue
            exp_crc = struct.unpack("<I", crc_b)[0]
            got_crc = zlib.crc32(chunk) & 0xFFFFFFFF
            if got_crc != exp_crc:
                ser.write(b"R")
                ser.flush()
                continue

            data.extend(chunk)
            full_crc = zlib.crc32(chunk, full_crc) & 0xFFFFFFFF
            ser.write(b"K")
            ser.flush()

        # Wait for SDGET_OK,<hex_crc>
        ok_line = None
        fin_deadline = time.time() + 5.0
        while time.time() < fin_deadline:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if line.startswith("SDGET_OK,"):
                ok_line = line
                break
            if line.startswith("SDGET_ERR"):
                raise RuntimeError(f"SDGET {fname} error: {line}")
        if not ok_line:
            raise TimeoutError(f"Missing SDGET_OK for {fname}")
        remote_crc = int(ok_line.split(",")[1], 16)
        if remote_crc != full_crc:
            raise RuntimeError(
                f"CRC mismatch for {fname}: got 0x{full_crc:08X} exp 0x{remote_crc:08X}"
            )
    finally:
        time.sleep(0.12)
        ser.baudrate = 115200
        ser.reset_input_buffer()

    with open(out_path, "wb") as f:
        f.write(data)
    elapsed = max(0.01, time.time() - t_start)
    print(f"  saved {fname}: {len(data)} bytes ({len(data)/elapsed/1024:.1f} KB/s, crc=0x{full_crc:08X})", flush=True)
    return len(data)


def parse_first_seen_s(ts: str):
    # "2000-01-01 HH:MM:SS"
    parts = ts.strip().split()
    if len(parts) != 2:
        return None
    hms = parts[1].split(":")
    if len(hms) != 3:
        return None
    try:
        return int(hms[0]) * 3600 + int(hms[1]) * 60 + int(hms[2])
    except ValueError:
        return None


def analyze_wardrive_csv(path: str, ouis: dict, lats: list, recs: list) -> None:
    fname = os.path.basename(path)
    print(f"\n=== ANALYSIS: {fname} ({os.path.getsize(path)} bytes) ===")
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        lines = f.read().splitlines()

    if not lines:
        print("  EMPTY FILE")
        return

    # Check if alerts.csv format
    if lines[0].startswith("UptimeSec,"):
        rows = list(csv.DictReader(lines))
        print(f"  Alert log rows: {len(rows)}")
        for r in rows[:50]:
            print(f"    t={r.get('UptimeSec')}s fix={r.get('HasFix')} ({r.get('Lat')},{r.get('Lon')}) {r.get('Category')} metric={r.get('Metric')} {r.get('Detail')}")
        return

    header_idx = 0
    if lines[0].startswith("WigleWifi-"):
        header_idx = 1
    if header_idx >= len(lines):
        print("  Header only (0 data rows)")
        return

    reader = csv.DictReader(lines[header_idx:])
    counts = {}
    times = []
    gaps = []
    prev_t = None
    prev_line = None

    fix_rows = 0
    first_fix_t = None
    last_fix_t = None
    fix_drops = []
    in_fix = False
    drop_start = None
    min_lat = min_lon = 999.0
    max_lat = max_lon = -999.0

    surv_hits = []
    poi_hits = {}  # poi_idx -> (min_dist, brand, dir_deg, ts, lat, lon, plat, plon)
    total = 0

    for row in reader:
        total += 1
        typ = (row.get("Type") or "").strip().upper()
        counts[typ] = counts.get(typ, 0) + 1
        mac = (row.get("MAC") or "").strip()
        ssid = (row.get("SSID") or "").strip()
        ts = (row.get("FirstSeen") or "").strip()
        rssi = (row.get("RSSI") or "").strip()
        ch = (row.get("Channel") or "").strip()

        t_s = parse_first_seen_s(ts)
        if t_s is not None:
            times.append(t_s)
            if prev_t is not None:
                dt = t_s - prev_t
                if dt < 0:
                    dt += 86400  # midnight wrap of synthetic clock
                if dt > 30:
                    gaps.append((dt, prev_line, f"{ts} ({typ} {mac} {ssid})"))
            prev_t = t_s
            prev_line = f"{ts} ({typ} {mac} {ssid})"

        try:
            lat = float(row.get("CurrentLatitude") or 0.0)
            lon = float(row.get("CurrentLongitude") or 0.0)
        except ValueError:
            lat = lon = 0.0

        has_fix = (abs(lat) > 0.001 or abs(lon) > 0.001)
        if has_fix:
            fix_rows += 1
            if first_fix_t is None:
                first_fix_t = ts
            last_fix_t = ts
            min_lat = min(min_lat, lat)
            max_lat = max(max_lat, lat)
            min_lon = min(min_lon, lon)
            max_lon = max(max_lon, lon)
            if not in_fix and drop_start is not None:
                fix_drops.append((drop_start, ts))
                drop_start = None
            in_fix = True

            hit = nearest_poi(lat, lon, lats, recs, 400.0)
            if hit is not None:
                pidx, dist_m, brand, dir_deg, plat, plon = hit
                prev = poi_hits.get(pidx)
                if prev is None or dist_m < prev[0]:
                    poi_hits[pidx] = (dist_m, brand, dir_deg, ts, lat, lon, plat, plon)
        else:
            if in_fix:
                drop_start = ts
                in_fix = False

        cat, reason = classify_row_surv(mac, ssid, typ, ouis)
        if cat:
            surv_hits.append((ts, cat, reason, typ, ch, rssi, mac, ssid, lat, lon))

    print(f"  Total rows: {total}  By type: {counts}")
    if total >= 8190:
        print(f"  [!] SATURATION WARNING: {total} rows >= old SEEN_MAX (8192)!")
    if total >= 4094:
        print(f"  [!] NODE CAP WARNING: {total} rows >= old RF_INTEL_MAX_NODES (4096)!")

    if times:
        span = max(times) - min(times)
        print(f"  FirstSeen range: {min(times)}s .. {max(times)}s (span {span}s = {span/60:.1f} min)")
    gaps.sort(key=lambda x: -x[0])
    if gaps:
        print(f"  Timestamp gaps > 30s ({len(gaps)} total, top 10):")
        for dt, a, b in gaps[:10]:
            print(f"    GAP {dt:5d}s: {a}  -->  {b}")
    else:
        print("  Timestamp gaps > 30s: NONE")

    pct = (fix_rows * 100.0 / total) if total else 0.0
    print(f"  GPS fix rows: {fix_rows}/{total} ({pct:.1f}%)")
    if fix_rows > 0:
        print(f"    First fix: {first_fix_t}  Last fix: {last_fix_t}")
        print(f"    BBox: lat [{min_lat:.6f}, {max_lat:.6f}]  lon [{min_lon:.6f}, {max_lon:.6f}]")
        if fix_drops:
            print(f"    Fix drop intervals ({len(fix_drops)}): {fix_drops[:10]}")

    print(f"  Surveillance OUI/name matches: {len(surv_hits)}")
    for ts, cat, reason, typ, ch, rssi, mac, ssid, lat, lon in surv_hits[:40]:
        print(f"    [{cat:5s}] {ts} {typ:6s} CH={ch:3s} RSSI={rssi:4s} {mac} '{ssid}' ({reason}) gps=({lat:.6f},{lon:.6f})")

    print(f"  ALPR POIs passed within 400m (GPS rows): {len(poi_hits)}")
    for pidx, (dist_m, brand, dir_deg, ts, lat, lon, plat, plon) in sorted(poi_hits.items(), key=lambda kv: kv[1][0]):
        flag = "<=250m ALERT" if dist_m <= 250.0 else "250-400m"
        print(f"    [{flag:12s}] {dist_m:5.1f}m {BRAND_NAMES.get(brand, 'ALPR'):14s} ts={ts} gps=({lat:.6f},{lon:.6f}) poi=({plat:.6f},{plon:.6f}) dir={dir_deg}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM9")
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--alpr-bin", default=DEFAULT_ALPR_BIN)
    ap.add_argument("--all", action="store_true", help="Also download non-CSV/JSON files (e.g. BMPs)")
    ap.add_argument("--include-legacy", action="store_true", help="Also download legacy WD*.CSV files")
    ap.add_argument("--analyze-only", action="store_true", help="Only analyze files already in --out-dir")
    args = ap.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    ouis = load_oui_table(OUI_C_PATH)
    lats, recs = load_alpr_pois(args.alpr_bin)
    print(f"Loaded {len(ouis)} OUI prefixes and {len(lats)} ALPR POIs", flush=True)

    downloaded = []
    if not args.analyze_only:
        ser = serial.Serial()
        ser.port = args.port
        ser.baudrate = 115200
        ser.timeout = 0.25
        ser.dtr = False
        ser.rts = False
        ser.open()
        try:
            time.sleep(0.3)
            stat = wait_for_sdstat(ser)
            print("Device:", stat, flush=True)
            files = sdls(ser)
            print(f"SD card files ({len(files)}):", flush=True)
            for name, sz in files:
                print(f"  {name:40s} {sz:10d} bytes", flush=True)

            for name, sz in files:
                lower = name.lower()
                if lower == "alpr_pois.bin" or lower == "alpr_pois.tmp":
                    continue
                is_current = (
                    (lower.startswith("wardrive-") and lower.endswith(".csv")) or
                    lower in ("alerts.csv", "eth_scan.csv", "usb_log.csv") or
                    (lower.startswith("intel-") and lower.endswith(".json"))
                )
                is_legacy = lower.startswith("wd") and lower.endswith(".csv")
                if not args.all:
                    if not is_current and not (args.include_legacy and is_legacy):
                        continue
                out_path = os.path.join(args.out_dir, name)
                print(f"Downloading {name} ({sz} bytes)...", flush=True)
                sdget(ser, name, out_path)
                downloaded.append(out_path)
        finally:
            ser.close()
    else:
        for name in sorted(os.listdir(args.out_dir)):
            downloaded.append(os.path.join(args.out_dir, name))

    for p in sorted(downloaded):
        if p.lower().endswith(".csv"):
            analyze_wardrive_csv(p, ouis, lats, recs)
        elif p.lower().endswith(".json"):
            print(f"\n=== JSON: {os.path.basename(p)} ({os.path.getsize(p)} bytes) ===")
            with open(p, "r", encoding="utf-8", errors="replace") as f:
                print(f.read()[:2000])


if __name__ == "__main__":
    main()
