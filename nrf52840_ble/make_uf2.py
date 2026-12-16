Import("env")
import os
import struct
import shutil

UF2_MAGIC_START0 = 0x0A324655
UF2_MAGIC_START1 = 0x9E5D5157
UF2_MAGIC_END    = 0x0AB16F30
UF2_FLAG_FAMILY  = 0x00002000
NRF52840_FAMILY  = 0xADA52840
APP_START_ADDR   = 0x00026000  # SoftDevice S140 v6.1.1 application origin

def hex_to_bin(hex_path):
    """Extract contiguous binary image starting at lowest address from Intel HEX."""
    mem = {}
    ext = 0
    with open(hex_path, "r", encoding="utf-8") as f:
        for raw in f:
            line = raw.strip()
            if not line.startswith(":") or len(line) < 11:
                continue
            n = int(line[1:3], 16)
            addr = int(line[3:7], 16)
            rtype = int(line[7:9], 16)
            if rtype == 4 and n >= 2:
                ext = int(line[9:13], 16) << 16
            elif rtype == 2 and n >= 2:
                ext = int(line[9:13], 16) << 4
            elif rtype == 0 and n > 0:
                base = ext + addr
                for i in range(n):
                    mem[base + i] = int(line[9 + 2 * i : 11 + 2 * i], 16)
    if not mem:
        return APP_START_ADDR, b""
    lo = min(mem.keys())
    hi = max(mem.keys()) + 1
    buf = bytearray([0xFF]) * (hi - lo)
    for k, v in mem.items():
        buf[k - lo] = v
    return lo, bytes(buf)

def build_uf2(source, target, env):
    hex_path = env.subst("$BUILD_DIR/${PROGNAME}.hex")
    if not os.path.exists(hex_path):
        print("make_uf2: hex not found:", hex_path)
        return

    base_addr, data = hex_to_bin(hex_path)
    if not data:
        print("make_uf2: empty image in", hex_path)
        return

    num_blocks = (len(data) + 255) // 256
    blocks = bytearray()
    for block_no in range(num_blocks):
        chunk = data[block_no * 256 : (block_no + 1) * 256]
        if len(chunk) < 256:
            chunk = chunk + b"\xFF" * (256 - len(chunk))
        hdr = struct.pack(
            "<IIIIIIII",
            UF2_MAGIC_START0,
            UF2_MAGIC_START1,
            UF2_FLAG_FAMILY,
            base_addr + block_no * 256,
            256,
            block_no,
            num_blocks,
            NRF52840_FAMILY,
        )
        pad = b"\x00" * (476 - 256)
        ftr = struct.pack("<I", UF2_MAGIC_END)
        blocks.extend(hdr + chunk + pad + ftr)

    build_uf2_path = os.path.join(os.path.dirname(hex_path), "nrf52840_ble.uf2")
    proj_uf2_path = os.path.join(env.subst("$PROJECT_DIR"), "nrf52840_ble.uf2")
    with open(build_uf2_path, "wb") as f:
        f.write(blocks)
    shutil.copyfile(build_uf2_path, proj_uf2_path)
    print(f"make_uf2: wrote {num_blocks} blocks ({len(data)} bytes app @ 0x{base_addr:X}) -> {proj_uf2_path}")

env.AddPostAction("$BUILD_DIR/${PROGNAME}.hex", build_uf2)
