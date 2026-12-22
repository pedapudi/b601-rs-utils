"""B601-RS classic CAN transport and the MIT commands shared by both control loops."""
import math
import socket
import struct
import time

HOST = 0xFD
CAN_EFF_FLAG = socket.CAN_EFF_FLAG
CAN_EFF_MASK = socket.CAN_EFF_MASK
FRAME = struct.Struct("=IB3x8s")
RATE = 100.0
DT = 1.0 / RATE
LIM = (
    [dict(p=4 * math.pi, v=50.0, t=36.0, kp=5000.0, kd=100.0)] * 3
    + [dict(p=4 * math.pi, v=33.0, t=14.0, kp=500.0, kd=5.0)] * 4
)
FAULTS = {16: "under-voltage", 17: "over-current", 18: "over-temperature",
          19: "encoder fault", 20: "stall/overload", 21: "uncalibrated"}


class Abort(Exception):
    """Stop the current operation."""


class FeedbackFault(Abort):
    """Motor feedback cannot be used to command a return trajectory."""


def parse_frame(raw):
    if len(raw) != FRAME.size:
        return None
    rid, dlc, data = FRAME.unpack(raw)
    if rid & ~CAN_EFF_MASK != CAN_EFF_FLAG or dlc != 8:
        return None
    ident = rid & CAN_EFF_MASK
    kind, motor = ident >> 24, (ident >> 8) & 0xFF
    if kind == 0 and ident & 0xFF == 0xFE:
        raise FeedbackFault(f"unexpected motor reset announcement (ID 0x{motor:02X})")
    if kind == 0x15:
        fault, warn = struct.unpack("<II", data)
        raise FeedbackFault(f"J{motor} fault report: fault 0x{fault:08X} warning 0x{warn:08X}")
    if kind in (2, 24):
        bad = [name for bit, name in FAULTS.items() if ident >> bit & 1]
        if bad:
            raise FeedbackFault(f"J{motor} fault bits: {', '.join(bad)}")
    return ident, data


def unexpected_traffic(reply):
    if reply and reply[0] >> 24 in (2, 24):
        ident = reply[0]
        mode = ("reset", "calibration", "enabled", "unknown")[(ident >> 22) & 3]
        return FeedbackFault(f"unsolicited J{(ident >> 8) & 255} feedback ({mode}), check controller ownership")
    return FeedbackFault("unexpected CAN traffic, check controller ownership")


def begin(sock, timeout, *, exclusive=False):
    """Separate transactions before sending. Never drain between motors in a batch."""
    deadline = time.monotonic() + timeout
    sock.setblocking(False)
    try:
        while time.monotonic() < deadline:
            try:
                raw = sock.recv(FRAME.size)
            except BlockingIOError:
                return deadline
            # Discard old replies but never swallow motor resets or fault reports.
            reply = parse_frame(raw)
            if exclusive:
                raise unexpected_traffic(reply)
        raise FeedbackFault("CAN backlog exceeded transaction deadline")
    finally:
        sock.settimeout(timeout)


def collect(sock, want_type, motors, deadline, host=HOST, index=None, *, exclusive=False):
    got = {}
    while len(got) < len(motors) and (left := deadline - time.monotonic()) > 0:
        sock.settimeout(left)
        try:
            raw = sock.recv(FRAME.size)
        except socket.timeout:
            break
        reply = parse_frame(raw)
        if time.monotonic() > deadline:
            break
        if reply is None:
            if exclusive:
                raise unexpected_traffic(reply)
            continue
        ident, data = reply
        m = (ident >> 8) & 0xFF
        if (ident >> 24 != want_type or m not in motors or ident & 0xFF != host
                or (index is not None and data[:4] != struct.pack("<H2x", index))):
            if exclusive:
                raise unexpected_traffic(reply)
            continue
        if m in got:
            raise FeedbackFault(f"J{m} duplicate reply within one transaction")
        got[m] = reply
    return got


def read_parameter(sock, motor, index, kind, host=HOST, timeout=0.05, tries=3, *, exclusive=False):
    if not 1 <= motor <= 7 or not 0 <= host <= 0xFF:
        raise ValueError("invalid B601-RS motor or host ID")
    cid = CAN_EFF_FLAG | (0x11 << 24) | (host << 8) | motor
    request = FRAME.pack(cid, 8, struct.pack("<H6x", index))
    for _ in range(tries):
        deadline = begin(sock, timeout, exclusive=exclusive)
        sock.send(request)
        reply = collect(sock, 0x11, [motor], deadline, host, index, exclusive=exclusive).get(motor)
        if reply is not None:
            ident, data = reply
            status = (ident >> 16) & 0xFF
            if status:
                raise FeedbackFault(f"J{motor} rejected read of 0x{index:04X} (status 0x{status:02X})")
            fmt = {"f32": "<f", "u32": "<I", "u8": "B"}[kind]
            value = struct.unpack_from(fmt, data, 4)[0]
            if not math.isfinite(value):
                raise FeedbackFault(f"J{motor} non-finite parameter 0x{index:04X}")
            return value
    raise FeedbackFault(f"J{motor}: no reply reading 0x{index:04X}")


def s16(x, xmax):
    if not math.isfinite(x):
        raise Abort("non-finite MIT setpoint")
    return int(round(max(-xmax, min(xmax, x)) / xmax * 32767)) + 32767


def u16(x, xmax):
    if not math.isfinite(x):
        raise Abort("non-finite MIT gain")
    return int(round(max(0.0, min(xmax, x)) / xmax * 65535))


class Bus:
    # Simulation subclasses replace send/collect and never create a socket.
    s = None
    _deadline = None

    def __init__(self, iface, active_ids, kp_list, kd_list):
        self.active_ids = list(active_ids)
        self.kp = list(kp_list)
        self.kd = list(kd_list)
        self.s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            self.s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
            self.s.bind((iface,))
        except OSError:
            self.close()
            raise
        self.enabled = []

    def send(self, cid, data):
        if self._deadline is None:
            self._deadline = begin(self.s, 0.05)
        left = self._deadline - time.monotonic()
        if left <= 0:
            raise FeedbackFault("CAN send deadline expired")
        self.s.settimeout(left)
        self.s.send(FRAME.pack(CAN_EFF_FLAG | cid, 8, data))

    def collect(self, want_type, motors, timeout):
        deadline, self._deadline = self._deadline, None
        if deadline is None:
            raise FeedbackFault("no active CAN request")
        return collect(self.s, want_type, motors, min(deadline, time.monotonic() + timeout))

    def read_param(self, m, index, kind):
        return read_parameter(self.s, m, index, kind)

    @staticmethod
    def decode(m, ident, data):
        limits = LIM[m - 1]
        p, _, t, temp = struct.unpack(">HHHH", data)
        return dict(mode=(ident >> 22) & 3, pos=(p - 32767) / 32767 * limits["p"],
                    tau=(t - 32767) / 32767 * limits["t"], temp=temp / 10)

    def send_mit(self, m, q, kp_scale, ff, v=0.0):
        i = m - 1
        limits = LIM[i]
        cid = (0x01 << 24) | (s16(ff, limits["t"]) << 8) | m
        self.send(cid, struct.pack(">HHHH", s16(q, limits["p"]), s16(v, limits["v"]),
                                   u16(self.kp[i] * kp_scale, limits["kp"]),
                                   u16(self.kd[i] * kp_scale, limits["kd"])))

    def mit_all(self, q_des, kp_scale, ff, v_des=None, motors=None):
        motors = self.active_ids if motors is None else motors
        if self.s is not None:
            self._deadline = begin(self.s, DT)
        for m in motors:
            i = m - 1
            self.send_mit(m, q_des[i], kp_scale, ff[i], v_des[i] if v_des else 0.0)
        got = self.collect(0x02, motors, DT)
        missing = [m for m in motors if m not in got]
        if missing:
            raise FeedbackFault(f"no status reply from {', '.join(f'J{m}' for m in missing)}")
        return {m: self.decode(m, *got[m]) for m in motors}

    def enable(self, m):
        self.send((0x03 << 24) | (HOST << 8) | m, bytes(8))
        self.enabled.append(m)
        r = self.collect(0x02, [m], 0.05).get(m)
        if r is None:
            raise FeedbackFault(f"J{m}: no reply to enable")
        status = self.decode(m, *r)
        if status["mode"] != 2 or status["temp"] > 70:
            raise FeedbackFault(f"J{m}: unexpected mode or temperature on enable: {status}")
        return status

    def disable(self, m):
        self.send((0x04 << 24) | (HOST << 8) | m, bytes(8))
        r = self.collect(0x02, [m], 0.05).get(m)
        return None if r is None else (r[0] >> 22) & 3

    def close(self):
        if self.s is not None:
            self.s.close()
            self.s = None
