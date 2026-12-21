"""Bragg side of hand guiding. Only the disposable relay owns SSH pipes."""
import errno
import json
import math
import os
import select
import signal
import socket
import struct
import sys
import time
from pathlib import Path

# One outstanding challenge prevents a backlog of heartbeats extending a lease.
# Five missed 100 ms exchanges end consent, independently of SSH's TCP timeout.
PERIOD = 0.1
LEASE = 0.5
TERMINAL = {"closed": 0, "disabled": 0, "fault": 2, "busy": 2}


def same_user(sock):
    _, uid, _ = struct.unpack("3i", sock.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
    return uid == os.getuid()


def telemetry(st):
    if not st:
        return {}
    axes = [st[m] for m in range(1, 7)]
    return {"degrees": [round(math.degrees(w["pos"]), 4) for w in axes],
            "drive_mode_J1_J6": [w["mode"] for w in axes],
            "torque_Nm": [round(w["tau"], 4) for w in axes],
            "temperature_C": [w["temp"] for w in axes]}


class Link:
    """Nonblocking controller endpoint, polled from the local control loop."""

    def __init__(self, listener, peer, return_on_loss):
        self.listener = listener
        self.peer = peer
        self.peer.setblocking(False)
        self.return_on_loss = return_on_loss
        self.lost = False
        self.seq = 0
        self.pending = None
        self.next_send = 0
        self.state = ""
        self.message = ""
        self.want_status = False
        self.history = []
        self.lift_requested = False

    def _drop(self):
        self.peer.close()
        self.peer = None
        self.pending = None
        self.lost = True
        self.history.append("link lost")
        self.want_status = True

    def _accept(self, st, snapshot):
        try:
            peer, _ = self.listener.accept()
        except OSError:
            return
        if not same_user(peer):
            peer.close()
            return
        peer.setblocking(False)
        policy = "return on loss" if self.return_on_loss else "hold on loss"
        if self.peer is not None:
            # Resolve a departed operator even if its last ACK is still queued.
            events = select.poll()
            events.register(self.peer, select.POLLRDHUP | select.POLLHUP | select.POLLERR)
            if events.poll(0) or (self.pending and time.monotonic() - self.pending[0] >= LEASE):
                self._drop()
        if self.peer is not None:
            # A second operator can see the current state but cannot take the lease.
            message = f"Another operator is connected. Controller is {self.state} ({policy})."
            if snapshot is not None:
                message += " Showing the last inspection."
            try:
                peer.send(json.dumps({
                    "id": 1, "state": "busy",
                    "message": message,
                    "status": snapshot if snapshot is not None else telemetry(st),
                }, allow_nan=False).encode())
            except (OSError, ValueError):
                pass
            peer.close()
            return
        self.peer = peer
        self.next_send = 0
        self.history.append("attached")
        self.message = (f"Attached to existing controller ({policy}). Guiding cannot resume. "
                        "Keep clear. Check status before requesting return. " + self.message).strip()

    def confirm_before_enable(self):
        """Require a fresh round-trip after planning, before any enable command."""
        if self.lost or self.pending is not None:
            raise RuntimeError("missing lift permission")
        self.next_send = 0
        self.poll("checking", {})
        while self.pending and not self.lost:
            time.sleep(0.005)
            if self.poll("checking", {}):
                raise RuntimeError("lift interrupted before enable")
        if self.lost:
            raise RuntimeError("lost connection before enable")

    def poll(self, state, st, *, snapshot=None):
        now = time.monotonic()
        if state != self.state:
            self.state = state
            self.history.append(state)
            self.next_send = 0
            self.want_status = True
        self._accept(st, snapshot)
        if self.peer is None:
            return ""
        try:
            if self.pending is not None:
                sent, offered = self.pending
                if now - sent >= LEASE:
                    self._drop()
                    return ""
                try:
                    raw = self.peer.recv(1024)
                except BlockingIOError:
                    return ""
                reply = json.loads(raw)
                if (not isinstance(reply, dict) or type(reply.get("id")) is not int
                        or reply["id"] != self.seq or not isinstance(reply.get("command"), str)):
                    self._drop()
                    return ""
                self.pending = None
                command = reply["command"]
                if command == "status":
                    self.want_status = True
                    self.next_send = 0
                    if snapshot is not None:
                        return "status"
                elif self.lost and command in ("lift", "guide on"):
                    self.message = "Guiding cannot resume after disconnect."
                elif command and command != "guide off" and offered != state:
                    self.message = "State changed. Command discarded."
                elif command == "quit" and snapshot is not None:
                    return command
                elif command in ("lift", "guide on", "guide off", "return"):
                    self.next_send = 0
                    return command
                elif command:
                    self.message = "Unknown command."
                return ""
            if now >= self.next_send:
                self.seq += 1
                prompt = {"id": self.seq, "state": state, "message": self.message}
                if self.lost:
                    prompt["recovery"] = True
                if self.want_status and (snapshot is not None or st):
                    prompt["status"] = snapshot if snapshot is not None else telemetry(st)
                self.peer.send(json.dumps(prompt, allow_nan=False).encode())
                self.pending = now, state
                self.next_send = now + PERIOD
                self.message = ""
                self.want_status = False
        except (OSError, ValueError, RecursionError):
            self._drop()
        return ""

    def finish(self, state, message):
        if self.peer:
            try:
                # CAN is finished. Drain the final heartbeat before closing the
                # seqpacket pair or the unread ACK can reset the relay socket.
                self.peer.settimeout(LEASE)
                if self.pending:
                    self.peer.recv(1024)
                self.peer.send(json.dumps({"id": self.seq + 1, "state": state,
                                           "message": message}).encode())
                self.peer.shutdown(socket.SHUT_WR)
                self.peer.recv(1024)
            except OSError:
                pass
            self.peer.close()
        self.listener.close()


def relay(sock):
    """Blocking stdin/out are confined to the SSH session, never the motor process."""
    with sock:
        while raw := sock.recv(8192):
            sys.stdout.buffer.write(raw + b"\n")
            sys.stdout.buffer.flush()
            state = json.loads(raw)["state"]
            if state in TERMINAL:
                return TERMINAL[state]
            line = sys.stdin.buffer.readline(1024)
            if not line.endswith(b"\n"):
                break
            sock.sendall(line)
    return 2


def connect_existing(address):
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as conn:
        try:
            conn.settimeout(LEASE)
            conn.connect(address)
        except OSError as exc:
            print(f"Existing controller unavailable ({exc}). No new controller started.", file=sys.stderr)
            return 2
        if not same_user(conn):
            print("Controller belongs to another user.", file=sys.stderr)
            return 2
        conn.settimeout(None)
        return relay(conn)


def worker(hardware, return_on_loss, attach, session):
    """One controller per user and mode. No network listener or persistent service."""
    mode = "hardware" if hardware else "simulation"
    address = f"\0b601-guide-{os.getuid()}-{mode}"
    if attach:
        return connect_existing(address)

    listener = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    # Binding elects one owner atomically, even for simultaneous SSH starts.
    try:
        listener.bind(address)
    except OSError as exc:
        listener.close()
        if exc.errno != errno.EADDRINUSE:
            raise
        return connect_existing(address)
    listener.listen(1)
    listener.setblocking(False)
    local, remote = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    if os.fork():
        listener.close()
        local.close()
        return relay(remote)

    # A dropped SSH session must not signal the controller or block its CAN loop.
    os.setsid()
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    remote.close()
    with open(os.devnull, "r+b", buffering=0) as null:
        for fd in (0, 1, 2):
            os.dup2(null.fileno(), fd)
    link = Link(listener, local, return_on_loss)
    state = "fault"
    try:
        message = session(link)
        state = "disabled" if link.lift_requested else "closed"
    except Exception as exc:  # noqa: BLE001 - report any uncaught failure at the process boundary
        message = f"{type(exc).__name__}: {exc}. Check drive state locally. Torque may persist."
    if not link.lift_requested:
        # A read-only inspection must preserve the last actual motion result.
        link.finish(state, message)
        os._exit(TERMINAL[state])
    try:
        # Save only after control has ended, including when the operator disconnected.
        folder = Path.home() / ".local/state/b601-rs-utils"
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / f"last-guide-{mode}.json"
        temp = path.with_suffix(".tmp")
        temp.write_text(json.dumps({"finished": time.time(), "state": state, "message": message,
                                    "return_on_loss": return_on_loss, "events": link.history}, indent=2) + "\n")
        temp.replace(path)
    except OSError:
        pass
    link.finish(state, message)
    os._exit(TERMINAL[state])
