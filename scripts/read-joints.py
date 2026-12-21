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
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from b601_can import FeedbackFault, read_parameter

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
    try:
        return read_parameter(s, motor, index, kind, host, timeout, tries), None
    except FeedbackFault as exc:
        return None, str(exc)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-i", "--iface", default="can0")
    ap.add_argument("--host", type=lambda x: int(x, 0), default=0xFD)
    ap.add_argument("--ids", default="1-7")
    ap.add_argument("--label", default="", help="note stored with the record, e.g. 'zero pose, gripper closed'")
    ap.add_argument("--log", default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                   "..", "calibration", "joint-readings.jsonl"))
    a = ap.parse_args()
    if not 0 <= a.host <= 0xFF:
        ap.error("--host must fit in one byte")
    lo, sep, hi = a.ids.partition("-")
    try:
        first = int(lo, 0)
        last = int(hi, 0) if sep else first
    except ValueError:
        ap.error("--ids requires a joint or an inclusive range, e.g. 1-7")
    if not 1 <= first <= last <= 7:
        ap.error("--ids requires an ascending range within 1-7")
    ids = range(first, last + 1)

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

    s.close()
    os.makedirs(os.path.dirname(os.path.abspath(a.log)), exist_ok=True)
    with open(a.log, "a") as f:
        f.write(json.dumps(record) + "\n")
    print(f"\nappended to {os.path.normpath(a.log)}" + (f"  (label: {a.label})" if a.label else ""))
    bad = [m for m, r in record["joints"].items() if not isinstance(r["mechPos"], float)]
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
