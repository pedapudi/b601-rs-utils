#!/usr/bin/env python3
"""Read-only CAN loss test for the Seeed reBot Arm B601-RS (RobStride motors).

The ONLY frame this sends is RobStride private-protocol communication type 0,
"Get device ID": 29-bit ID (0 << 24) | (host << 8) | motor, 8 zero bytes.
A motor answers with ID (0 << 24) | (motor << 8) | 0xFE and its 64-bit MCU UID.
It does not enable, move, zero, or configure anything (RobStride manual 4.1.1).

Phases:
  discover    ping each ID once, report who answers (UID, latency)
  sequential  ping one motor, wait for its reply, next motor; repeat
  burst       send one ping to every motor back-to-back, collect replies;
              repeat at a fixed rate (default 200 Hz, about 40% bus load with 7 motors)

Counts replies, timeouts, late replies, write errors (e.g. ENOBUFS), socket-level
drops (SO_RXQ_OVFL), CAN error frames, and the interface's error counters
before and after. Standard library only; no root needed once can0 is up.
"""
import argparse
import errno
import json
import socket
import statistics
import struct
import subprocess
import sys
import time

CAN_EFF_FLAG, CAN_RTR_FLAG, CAN_ERR_FLAG = 0x80000000, 0x40000000, 0x20000000
CAN_EFF_MASK = 0x1FFFFFFF
SO_RXQ_OVFL = 40  # Linux; not exported by Python's socket module
FRAME = struct.Struct("=IB3x8s")
ERR_CLASSES = {0x1: "tx-timeout", 0x2: "lost-arb", 0x4: "controller", 0x8: "protocol",
               0x10: "transceiver", 0x20: "no-ack", 0x40: "bus-off", 0x80: "bus-error",
               0x100: "restarted", 0x200: "counters"}


def parse_ids(text):
    ids = []
    for part in text.split(","):
        if "-" in part:
            a, b = part.split("-")
            ids.extend(range(int(a, 0), int(b, 0) + 1))
        else:
            ids.append(int(part, 0))
    if any(not 0 < i < 0xFE for i in ids):
        sys.exit("motor ids must be 1..253")
    return ids


def link_stats(iface):
    d = json.loads(subprocess.check_output(["ip", "-j", "-s", "-d", "link", "show", iface]))[0]
    info = d["linkinfo"]
    s = {"state": info["info_data"].get("state"),
         "berr_tx": info["info_data"].get("berr_counter", {}).get("tx"),
         "berr_rx": info["info_data"].get("berr_counter", {}).get("rx"),
         "txqlen": d.get("txqlen"),
         "up": "UP" in d.get("flags", [])}
    s.update({f"x_{k}": v for k, v in info.get("info_xstats", {}).items()})
    for direction in ("rx", "tx"):
        s.update({f"{direction}_{k}": v for k, v in d["stats64"][direction].items()})
    return s


class Bus:
    def __init__(self, iface, host):
        self.host = host
        self.s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_ERR_FILTER, CAN_EFF_MASK)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self.s.setsockopt(socket.SOL_SOCKET, SO_RXQ_OVFL, 1)
        self.s.bind((iface,))
        self.sock_drops = 0
        self.err_frames = {}
        self.unexpected = 0
        self.write_errors = {}

    def ping(self, motor):
        """Send one type-0 Get-device-ID request. Returns True if the kernel accepted it."""
        cid = CAN_EFF_FLAG | (0x00 << 24) | (self.host << 8) | motor
        try:
            self.s.send(FRAME.pack(cid, 8, bytes(8)))
            return True
        except OSError as e:
            name = errno.errorcode.get(e.errno, str(e.errno))
            self.write_errors[name] = self.write_errors.get(name, 0) + 1
            return False

    def recv(self, deadline):
        """Return (motor, uid_hex, t) for the next type-0 reply, or None at deadline.
        Error frames and other traffic are tallied, not returned."""
        while True:
            left = deadline - time.perf_counter()
            if left <= 0:
                return None
            self.s.settimeout(left)
            try:
                data, anc, _, _ = self.s.recvmsg(16, socket.CMSG_SPACE(4))
            except socket.timeout:
                return None
            t = time.perf_counter()
            for level, ctype, cdata in anc:
                if level == socket.SOL_SOCKET and ctype == SO_RXQ_OVFL:
                    self.sock_drops = struct.unpack("=I", cdata[:4])[0]
            cid, dlc, payload = FRAME.unpack(data)
            if cid & CAN_ERR_FLAG:
                c = cid & CAN_EFF_MASK
                for bit, name in ERR_CLASSES.items():
                    if c & bit:
                        self.err_frames[name] = self.err_frames.get(name, 0) + 1
                continue
            ident = cid & CAN_EFF_MASK
            if (cid & CAN_EFF_FLAG and not cid & CAN_RTR_FLAG
                    and (ident >> 24) == 0x00 and (ident & 0xFF) == 0xFE):
                return (ident >> 8) & 0xFF, payload[:dlc].hex(), t
            self.unexpected += 1


def pct(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(round(p / 100 * (len(xs) - 1))))]


def lat_summary(lat_s):
    if not lat_s:
        return "-"
    ms = [x * 1000 for x in lat_s]
    return (f"min {min(ms):.2f} / median {statistics.median(ms):.2f} / "
            f"p99 {pct(ms, 99):.2f} / max {max(ms):.2f} ms")


def discover(bus, ids, timeout):
    found = {}
    for m in ids:
        t0 = time.perf_counter()
        if not bus.ping(m):
            print(f"  id 0x{m:02X}: write failed")
            continue
        deadline = t0 + timeout
        while True:
            r = bus.recv(deadline)
            if r is None:
                print(f"  id 0x{m:02X}: no reply")
                break
            motor, uid, t = r
            if motor == m:
                found[m] = uid
                print(f"  id 0x{m:02X}: reply, UID {uid}, {1000 * (t - t0):.2f} ms")
                break
    return found


def sequential(bus, motors, rounds, timeout):
    sent = {m: 0 for m in motors}
    got = {m: 0 for m in motors}
    late = 0
    lat = []
    for _ in range(rounds):
        for m in motors:
            t0 = time.perf_counter()
            if not bus.ping(m):
                continue
            sent[m] += 1
            deadline = t0 + timeout
            while True:
                r = bus.recv(deadline)
                if r is None:
                    break
                motor, _, t = r
                if motor == m:
                    got[m] += 1
                    lat.append(t - t0)
                    break
                late += 1  # a reply to an earlier request that had already timed out
    return sent, got, late, lat


def burst(bus, motors, rounds, rate_hz, timeout):
    sent = {m: 0 for m in motors}
    got = {m: 0 for m in motors}
    late = 0
    lat = []
    period = 1.0 / rate_hz
    next_t = time.perf_counter()
    overruns = 0
    for _ in range(rounds):
        t0 = time.perf_counter()
        pending = set()
        for m in motors:
            if bus.ping(m):
                sent[m] += 1
                pending.add(m)
        deadline = t0 + timeout
        while pending:
            r = bus.recv(deadline)
            if r is None:
                break
            motor, _, t = r
            if motor in pending:
                pending.discard(motor)
                got[motor] += 1
                lat.append(t - t0)
            else:
                late += 1
        next_t += period
        sleep = next_t - time.perf_counter()
        if sleep > 0:
            time.sleep(sleep)
        else:
            overruns += 1
            next_t = time.perf_counter()
    return sent, got, late, lat, overruns


def report(name, motors, sent, got, late, lat, elapsed, extra=""):
    ts, tg = sum(sent.values()), sum(got.values())
    loss = 100.0 * (ts - tg) / ts if ts else 0.0
    print(f"\n[{name}] {ts} requests, {tg} replies, {ts - tg} missing ({loss:.3f}% loss), "
          f"{late} late, {elapsed:.1f} s, {2 * tg / elapsed:.0f} frames/s on the bus{extra}")
    print(f"  round-trip latency: {lat_summary(lat)}")
    for m in motors:
        if sent[m] != got[m]:
            print(f"  id 0x{m:02X}: {sent[m] - got[m]} of {sent[m]} missing")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-i", "--iface", default="can0")
    ap.add_argument("--host", type=lambda x: int(x, 0), default=0xFD, help="host CAN id (Seeed uses 0xFD)")
    ap.add_argument("--ids", default="1-7", help="motor ids, e.g. 1-7 or 1,2,0x7F (default 1-7)")
    ap.add_argument("--seq-rounds", type=int, default=300, help="sequential rounds (each pings every motor once)")
    ap.add_argument("--burst-rounds", type=int, default=2000, help="burst rounds")
    ap.add_argument("--rate", type=float, default=200.0, help="burst rounds per second (default 200)")
    ap.add_argument("--timeout-ms", type=float, default=20.0, help="reply timeout per request/round")
    ap.add_argument("--discover-only", action="store_true")
    a = ap.parse_args()
    if not 0 <= a.host <= 0xFF:
        sys.exit("--host must be 0..255")
    ids = parse_ids(a.ids)
    timeout = a.timeout_ms / 1000

    before = link_stats(a.iface)
    if not before["up"]:
        sys.exit(f"{a.iface} is down; run scripts/can-up.sh first")
    print(f"{a.iface}: state {before['state']}, txqueuelen {before['txqlen']}, host id 0x{a.host:02X}")
    if before["state"] != "ERROR-ACTIVE":
        print(f"warning: {a.iface} is {before['state']} before the test started")

    bus = Bus(a.iface, a.host)
    print("\n[discover] type 0 Get-device-ID, one ping per id (200 ms timeout)")
    found = discover(bus, ids, 0.2)
    motors = [m for m in ids if m in found]
    if not motors:
        print("\nno motor answered. Check: 48 V arm power on, CAN_H/CAN_L not swapped, termination, "
              "bitrate 1 Mbit/s, motor ids (factory default may be 0x7F: try --ids 0x7F)")
    elif not a.discover_only:
        t = time.perf_counter()
        r = sequential(bus, motors, a.seq_rounds, timeout)
        report("sequential", motors, *r, time.perf_counter() - t)
        t = time.perf_counter()
        sent, got, late, lat, overruns = burst(bus, motors, a.burst_rounds, a.rate, timeout)
        extra = f", target {a.rate:.0f} Hz" + (f", {overruns} rounds overran the period" if overruns else "")
        report("burst", motors, sent, got, late, lat, time.perf_counter() - t, extra)

    time.sleep(0.05)
    after = link_stats(a.iface)
    print("\n[host side]")
    print(f"  write errors: {bus.write_errors or 'none'}; socket receive-queue drops: {bus.sock_drops}")
    print(f"  CAN error frames: {bus.err_frames or 'none'}; unexpected non-reply frames: {bus.unexpected}")
    print(f"[interface {a.iface}] state {before['state']} -> {after['state']}, "
          f"berr-counter tx {after['berr_tx']} rx {after['berr_rx']}")
    keys = ["x_bus_error", "x_error_warning", "x_error_passive", "x_bus_off", "x_restarts",
            "x_arbitration_lost", "rx_errors", "rx_dropped", "rx_over_errors", "tx_errors", "tx_dropped"]
    deltas = {k.removeprefix("x_"): after[k] - before[k] for k in keys if k in after and k in before}
    nonzero = {k: v for k, v in deltas.items() if v}
    print(f"  counter increases during test: {nonzero or 'none'}")
    print(f"  tx_packets +{after['tx_packets'] - before['tx_packets']}, "
          f"rx_packets +{after['rx_packets'] - before['rx_packets']}")
    bad = (nonzero or bus.write_errors or bus.err_frames or bus.sock_drops
           or after["state"] != "ERROR-ACTIVE" or not motors)
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
