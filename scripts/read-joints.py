#!/usr/bin/env python3
"""Read-only snapshot of the B601-RS joints (RobStride private protocol, type 17 only).

For each motor reads: mechPos (0x7019, rad), zero_sta (0x7029), add_offset (0x702B),
VBUS (0x701C). Prints a table and appends one JSON record to a log file so readings
taken in a known pose (e.g. the zero pose) are kept.

Only sends communication type 17 "read single parameter" (RobStride manual 4.1.6):
ID (0x11 << 24) | (host << 8) | motor, data [idx_lo, idx_hi, 0, 0, 0, 0, 0, 0].
It does not enable, move, zero or write anything.
"""
import argparse
import datetime
import json
import math
import os
import socket
import struct
import sys
import time

CAN_EFF_FLAG, CAN_ERR_FLAG, CAN_EFF_MASK = 0x80000000, 0x20000000, 0x1FFFFFFF
FRAME = struct.Struct("=IB3x8s")
PARAMS = [  # (name, index, kind)
    ("mechPos", 0x7019, "f32"),
    ("zero_sta", 0x7029, "u8"),
    ("add_offset", 0x702B, "f32"),
    ("VBUS", 0x701C, "f32"),
]
JOINTS = {1: "J1 base yaw", 2: "J2 shoulder", 3: "J3 elbow", 4: "J4 wrist",
          5: "J5 wrist", 6: "J6 wrist roll", 7: "J7 gripper"}


def read_param(s, host, motor, index, kind, timeout=0.05, tries=3):
    """Return (value, None) or (None, reason)."""
    cid = CAN_EFF_FLAG | (0x11 << 24) | (host << 8) | motor
    req = FRAME.pack(cid, 8, struct.pack("<H6x", index))
    for _ in range(tries):
        s.send(req)
        deadline = time.monotonic() + timeout
        while (left := deadline - time.monotonic()) > 0:
            s.settimeout(left)
            try:
                rid, dlc, data = FRAME.unpack(s.recv(16))
            except socket.timeout:
                break
            if rid & CAN_ERR_FLAG or not rid & CAN_EFF_FLAG:
                continue
            ident = rid & CAN_EFF_MASK
            if (ident >> 24) != 0x11 or ((ident >> 8) & 0xFF) != motor:
                continue
            if struct.unpack_from("<H", data)[0] != index:
                continue
            status = (ident >> 16) & 0xFF
            if status:
                return None, f"rejected (status 0x{status:02X})"
            if kind == "f32":
                return struct.unpack_from("<f", data, 4)[0], None
            return data[4], None
    return None, "no reply"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-i", "--iface", default="can0")
    ap.add_argument("--host", type=lambda x: int(x, 0), default=0xFD)
    ap.add_argument("--ids", default="1-7")
    ap.add_argument("--label", default="", help="note stored with the record, e.g. 'zero pose, gripper closed'")
    ap.add_argument("--log", default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                   "..", "calibration", "joint-readings.jsonl"))
    a = ap.parse_args()
    lo, _, hi = a.ids.partition("-")
    ids = list(range(int(lo, 0), int(hi or lo, 0) + 1))

    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.bind((a.iface,))
    now = datetime.datetime.now().astimezone().isoformat(timespec="seconds")
    record = {"time": now, "label": a.label, "iface": a.iface, "host": a.host, "joints": {}}

    print(f"{'joint':<15} {'mechPos rad':>12} {'deg':>9} {'zero_sta':>9} {'add_offset':>11} {'VBUS V':>8}")
    for m in ids:
        row = {}
        for name, idx, kind in PARAMS:
            val, err = read_param(s, a.host, m, idx, kind)
            row[name] = val if err is None else err
        record["joints"][str(m)] = row
        pos = row["mechPos"]
        def fmt(v, f):
            return format(v, f) if isinstance(v, (int, float)) else str(v)
        deg = fmt(math.degrees(pos), "9.2f") if isinstance(pos, float) else "-"
        print(f"{JOINTS.get(m, f'id {m}'):<15} {fmt(pos, '12.4f'):>12} {deg:>9} "
              f"{fmt(row['zero_sta'], 'd'):>9} {fmt(row['add_offset'], '11.4f'):>11} {fmt(row['VBUS'], '8.2f'):>8}")

    os.makedirs(os.path.dirname(os.path.abspath(a.log)), exist_ok=True)
    with open(a.log, "a") as f:
        f.write(json.dumps(record) + "\n")
    print(f"\nappended to {os.path.normpath(a.log)}" + (f"  (label: {a.label})" if a.label else ""))
    bad = [m for m, r in record["joints"].items() if not isinstance(r["mechPos"], float)]
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
