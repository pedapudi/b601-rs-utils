"""Single-owner J7 command loop on the CAN host. Never rearm a timed-out session."""
import math
import multiprocessing
import signal
import time
from contextlib import contextmanager

from b601_can import Abort, DT, FeedbackFault

# Allow one missed 100 Hz command. Reserve one more period for stop + reply
# before the 30 ms drive timeout. This is a host scheduling target, not a
# guarantee against a stalled OS, CAN failure or loss of motor power.
LEASE = 2 * DT
STOP_BUDGET = LEASE + DT


def _serve(channel, drive, cap, clock=time):
    """Only this process can issue commands during a session. No queued replay."""
    last = None
    reason = "controller closed"
    reset = None
    stopped = None
    try:
        channel.send(("ready", None))
        while True:
            wait = 2.0 if last is None else last + LEASE - clock.monotonic()
            if wait <= 0 or not channel.poll(wait):
                reason = "expired" if last is not None else "idle"
                break
            op, issued, effort = channel.recv()
            now = clock.monotonic()
            if op == "stop":
                reason = "requested"
                break
            if last is not None and now >= last + LEASE:
                reason = "expired"
                break
            if not 0 <= now - issued < DT or (last is not None and issued <= last):
                raise FeedbackFault("stale J7 request")
            if op == "enable" and last is None:
                last = issued
                status = drive.enable()
            elif op == "effort" and last is not None and abs(effort) <= cap:
                last = issued
                status = drive.effort(effort)
            else:
                raise FeedbackFault("invalid J7 command or effort")
            if (status["mode"] != 2 or not status["temp"] <= 70
                    or clock.monotonic() >= issued + DT):
                raise FeedbackFault("invalid or late J7 response")
            channel.send(("status", status))
    except (Abort, EOFError, OSError, KeyboardInterrupt) as exc:
        reason = str(exc) or "controller closed"
    finally:
        if drive.possibly_enabled:
            try:
                reset = drive.disable()
                stopped = clock.monotonic()
            except (Abort, OSError) as exc:
                reason += f", J7 stop unconfirmed: {exc}"
        elapsed = (stopped - last) * 1000 if stopped is not None else None
        try:
            channel.send(("ended", dict(reason=reason, ack_ms=elapsed, reset=reset)))
        except (EOFError, OSError):
            pass
        channel.close()


def _worker(channel, drive, cap):
    # A lost terminal must not interrupt the child's stop transaction.
    for sig in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, signal.SIG_IGN)
    _serve(channel, drive, cap)


class GuardedDrive:
    def __init__(self, channel, drive):
        self.channel = channel
        self.drive = drive
        self.possibly_enabled = False
        self.outcome = None

    def receive(self, expected, wait):
        if not self.channel.poll(wait):
            raise FeedbackFault("J7 worker did not respond")
        kind, value = self.channel.recv()
        if kind == "ended":
            self.outcome = value
            self.possibly_enabled = value["reset"] is None
        if kind != expected:
            raise FeedbackFault(f"J7 worker {kind}: {value}")
        return value

    def command(self, op, effort=0.0):
        if self.outcome is not None:
            raise FeedbackFault("J7 session ended")
        self.channel.send((op, time.monotonic(), effort))
        return self.receive("status", STOP_BUDGET)

    def enable(self):
        if self.outcome is not None or self.possibly_enabled:
            raise FeedbackFault("J7 session cannot rearm")
        self.possibly_enabled = True
        return self.command("enable")

    def effort(self, torque):
        if not self.possibly_enabled and self.outcome is None and torque == 0:
            # The existing reset-mode check precedes any worker command.
            return self.drive.effort(0)
        return self.command("effort", torque)

    def disable(self):
        if self.outcome is None:
            self.channel.send(("stop", time.monotonic(), 0.0))
            self.receive("ended", STOP_BUDGET)
        result = self.outcome
        if result["reason"] != "requested" or not result["reset"] or result["ack_ms"] > STOP_BUDGET * 1000:
            raise FeedbackFault(f"J7 session stopped: {result}")
        return result["reset"]


@contextmanager
def guarded(drive, cap):
    if not math.isfinite(cap) or cap < 0 or drive.possibly_enabled:
        raise Abort("invalid J7 guard startup")
    ctx = multiprocessing.get_context("spawn")
    local, remote = ctx.Pipe()
    worker = ctx.Process(target=_worker, args=(remote, drive, cap))
    worker.start()
    remote.close()
    proxy = GuardedDrive(local, drive)
    try:
        proxy.receive("ready", 5)
        yield proxy
    finally:
        # EOF also causes a stop when the controller exits mid-cycle.
        local.close()
        worker.join(1)
        if worker.exitcode != 0 or proxy.possibly_enabled:
            if worker.exitcode is not None and proxy.possibly_enabled:
                drive.disable()
                raise FeedbackFault(f"J7 worker failed, separate stop confirmed: {proxy.outcome}")
            raise FeedbackFault(f"J7 worker exit {worker.exitcode}, verify disable at cutoff: {proxy.outcome}")
