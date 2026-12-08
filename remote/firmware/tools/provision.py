#!/usr/bin/env python3
"""Provision LoRa keyfobs: generate identity, build per-device hex, flash via MPLAB IPE (PICkit)."""
import argparse
import glob
import json
import os
import re
import secrets
import subprocess
import sys
import tempfile
import time
from pathlib import Path

FW = Path(__file__).resolve().parent.parent
KEYS = FW / "keys"
HEX = FW / "build" / "keyfob.hex"
DEVICE = "12LF1552"

HEF_PROV, HEF_JOURNAL, HEF_ROWS, ROW = 0x780, 0x7A0, 6, 16
PROV_MAGIC, JOURNAL_MAGIC = 0x4B, 0xC5
CONFIG1, CP_BIT = 0x8007, 0x80
HDR_KEYFOB, CMD_PRESS = 0x11, 0x01


def xtea_encrypt(block: bytes, key: bytes) -> bytes:
    v0, v1 = int.from_bytes(block[:4], "big"), int.from_bytes(block[4:], "big")
    k = [int.from_bytes(key[i:i + 4], "big") for i in range(0, 16, 4)]
    s, m = 0, 0xFFFFFFFF
    for _ in range(32):
        v0 = (v0 + ((((v1 << 4) ^ (v1 >> 5)) + v1) ^ (s + k[s & 3]))) & m
        s = (s + 0x9E3779B9) & m
        v1 = (v1 + ((((v0 << 4) ^ (v0 >> 5)) + v0) ^ (s + k[(s >> 11) & 3]))) & m
    return v0.to_bytes(4, "big") + v1.to_bytes(4, "big")


def mac(body: bytes, key: bytes) -> bytes:
    m = body + bytes(16 - len(body))
    x = xtea_encrypt(m[:8], key)
    return xtea_encrypt(bytes(a ^ b for a, b in zip(x, m[8:])), key)


def packet(hdr: int, dev_id: bytes, ctr: int, cmd: int, data: int, key: bytes) -> bytes:
    body = bytes([hdr]) + dev_id + ctr.to_bytes(4, "big") + bytes([cmd, data])
    return body + mac(body, key)


def verify(pkt: bytes, key: bytes) -> bool:
    return len(pkt) == 19 and secrets.compare_digest(mac(pkt[:11], key), pkt[11:])


def read_hex(path: Path) -> dict[int, int]:
    words, base, raw = {}, 0, {}
    for line in path.read_text().split():
        n, addr, typ = int(line[1:3], 16), int(line[3:7], 16), int(line[7:9], 16)
        data = bytes.fromhex(line[9:9 + 2 * n])
        if typ == 4:
            base = int.from_bytes(data, "big") << 16
        elif typ == 0:
            for i, b in enumerate(data):
                raw[base + addr + i] = b
    for a in sorted(raw):
        if a % 2 == 0:
            words[a // 2] = raw[a] | (raw.get(a + 1, 0) << 8)
    return words


def write_hex(words: dict[int, int], path: Path) -> None:
    raw = {}
    for w, v in words.items():
        raw[2 * w], raw[2 * w + 1] = v & 0xFF, v >> 8
    out, upper, addrs = [], None, sorted(raw)

    def rec(addr: int, typ: int, data: bytes) -> str:
        r = bytes([len(data), addr >> 8, addr & 0xFF, typ]) + data
        return ":" + (r + bytes([-sum(r) & 0xFF])).hex().upper()

    i = 0
    while i < len(addrs):
        start = addrs[i]
        if start >> 16 != upper:
            upper = start >> 16
            out.append(rec(0, 4, upper.to_bytes(2, "big")))
        chunk = [raw[start]]
        while (i + len(chunk) < len(addrs) and len(chunk) < 16
               and addrs[i + len(chunk)] == start + len(chunk) and (start + len(chunk)) >> 16 == upper):
            chunk.append(raw[start + len(chunk)])
        out.append(rec(start & 0xFFFF, 0, bytes(chunk)))
        i += len(chunk)
    out.append(":00000001FF")
    path.write_text("\n".join(out) + "\n")


def journal_row(limit: int) -> list[int]:
    b = limit.to_bytes(4, "big")
    chk = 0x5A ^ b[0] ^ b[1] ^ b[2] ^ b[3]
    return [JOURNAL_MAGIC, *b, chk] + [0xFF] * (ROW - 6)


def journal_limit(words: dict[int, int]) -> int | None:
    best = None
    for r in range(HEF_ROWS):
        row = [words.get(HEF_JOURNAL + r * ROW + i, 0x3FFF) for i in range(6)]
        if row[0] != JOURNAL_MAGIC or row[5] != 0x5A ^ row[1] ^ row[2] ^ row[3] ^ row[4]:
            continue
        v = int.from_bytes(bytes(row[1:5]), "big")
        best = v if best is None else max(best, v)
    return best


def ipecmd() -> str:
    if os.environ.get("IPECMD"):
        return os.environ["IPECMD"]
    found = sorted(glob.glob("/opt/microchip/mplabx/v*/mplab_platform/mplab_ipe/ipecmd.sh"))
    if not found:
        sys.exit("ipecmd.sh not found; set IPECMD")
    return found[-1]


def ipe(tool: str, *args: str) -> str:
    cmd = [ipecmd(), f"-TP{tool}", f"-P{DEVICE}", *args]
    r = subprocess.run(cmd, cwd=Path(cmd[0]).parent, capture_output=True, text=True)
    return r.stdout + r.stderr


def ensure_unpowered(tool: str) -> None:
    for _ in range(5):
        if "Target voltage detected" not in ipe(tool, "-I"):
            return
        time.sleep(3)
    sys.exit("Target has its own supply: remove the CR2032 before flashing (the PICkit powers the board).")


def read_device(tool: str) -> dict[int, int]:
    ensure_unpowered(tool)
    with tempfile.TemporaryDirectory() as d:
        out = Path(d) / "read.hex"
        log = ipe(tool, "-W3.3", f"-GF{out}")
        if "Read successfully" not in log or not out.exists():
            sys.exit("Reading the device failed:\n" + log)
        return read_hex(out)


def flash(tool: str, words: dict[int, int]) -> None:
    ensure_unpowered(tool)
    with tempfile.TemporaryDirectory() as d:
        out = Path(d) / "keyfob-provisioned.hex"
        write_hex(words, out)
        log = ipe(tool, "-W3.3", "-M", f"-F{out}", "-OL")
        if "Program Succeeded" not in log or "Programming/Verify complete" not in log:
            sys.exit("Flashing failed:\n" + log)


def image(ident: dict, limit: int, protect: bool, hex_path: str | None = None) -> dict[int, int]:
    if hex_path is None:
        subprocess.run(["make", "-s", "-C", str(FW)], check=True)
    words = read_hex(Path(hex_path) if hex_path else HEX)
    if any(HEF_PROV <= w < 0x800 for w in words):
        sys.exit("Firmware overlaps the HEF area")
    prov = [PROV_MAGIC, *bytes.fromhex(ident["id"]), *bytes.fromhex(ident["key"])]
    for i, b in enumerate(prov):
        words[HEF_PROV + i] = b
    for i, b in enumerate(journal_row(limit)):
        words[HEF_JOURNAL + i] = b
    if protect:
        words[CONFIG1] = words.get(CONFIG1, 0x3FFF) & ~CP_BIT
    return words


def secrets_snippet(ident: dict) -> str:
    return f'lora_keyfob_{ident["name"]}: "{ident["id"]}:{ident["key"]}"'


def cmd_new(a) -> None:
    name = re.sub(r"[^a-z0-9_]", "_", a.name.lower())
    dev_id = a.id or secrets.token_hex(4)
    path = KEYS / f"{name}.json"
    if path.exists():
        sys.exit(f"{path} exists; use 'flash --keyfile {path}' to reflash it")
    ident = {"name": name, "id": dev_id.lower(), "key": secrets.token_hex(16), "protected": a.protect}
    words = image(ident, 0, a.protect, a.hex)
    KEYS.mkdir(exist_ok=True)
    path.write_text(json.dumps(ident, indent=2) + "\n")
    os.chmod(path, 0o600)
    if not a.no_flash:
        flash(a.tool, words)
    print(f"Keyfob '{name}' id {ident['id']} provisioned; identity saved to {path}")
    print("Add to esphome/secrets.yaml:\n  " + secrets_snippet(ident))


def cmd_flash(a) -> None:
    ident = json.loads(Path(a.keyfile).read_text())
    if a.counter is not None:
        limit = a.counter
    else:
        dev = read_device(a.tool)
        prov = [dev.get(HEF_PROV + i, 0x3FFF) for i in range(5)]
        if prov[0] != PROV_MAGIC or bytes(prov[1:5]).hex() != ident["id"]:
            sys.exit("Device does not hold this identity (or is code-protected); pass --counter N "
                     "with N above the last counter the base accepted")
        limit = journal_limit(dev) or 0
    flash(a.tool, image(ident, limit, a.protect or ident.get("protected", False), a.hex))
    print(f"Reflashed '{ident['name']}' (id {ident['id']}), counter resumes at {limit}")


def cmd_decode(a) -> None:
    ident = json.loads(Path(a.keyfile).read_text())
    p = bytes.fromhex(a.packet)
    ok = verify(p, bytes.fromhex(ident["key"]))
    print(f"hdr={p[0]:#04x} id={p[1:5].hex()} ctr={int.from_bytes(p[5:9], 'big')} cmd={p[9]:#04x} "
          f"vdd={262.1 / p[10]:.2f}V mac={'OK' if ok else 'BAD'}")


def cmd_vector(_a) -> None:
    key, dev_id = bytes(range(16)), bytes.fromhex("deadbeef")
    for ctr in (0, 1, 16, 0x01020304):
        print(packet(HDR_KEYFOB, dev_id, ctr, CMD_PRESS, 0x57, key).hex())


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--tool", default="PK5", help="IPE tool id without -TP prefix (PK5, PK4, ...)")
    p.add_argument("--hex", help="use this firmware hex (e.g. from a GitHub release) instead of building")
    sub = p.add_subparsers(dest="cmd", required=True)
    n = sub.add_parser("new", help="generate a new identity and flash it")
    n.add_argument("name")
    n.add_argument("--id", help="8 hex digits; random if omitted")
    n.add_argument("--protect", action="store_true", help="enable code protection (key cannot be read back)")
    n.add_argument("--no-flash", action="store_true")
    f = sub.add_parser("flash", help="reflash firmware keeping an existing identity")
    f.add_argument("--keyfile", required=True)
    f.add_argument("--counter", type=int, help="start counter (needed if the device cannot be read)")
    f.add_argument("--protect", action="store_true")
    d = sub.add_parser("decode", help="check a received packet")
    d.add_argument("--keyfile", required=True)
    d.add_argument("packet", help="19 bytes as hex")
    sub.add_parser("vector", help="print MAC test vectors")
    a = p.parse_args()
    {"new": cmd_new, "flash": cmd_flash, "decode": cmd_decode, "vector": cmd_vector}[a.cmd](a)


if __name__ == "__main__":
    main()
