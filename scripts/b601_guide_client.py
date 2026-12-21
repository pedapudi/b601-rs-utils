"""Interactive workstation client for the B601-RS hand-guide SSH worker."""
import json
import os
import re
import select
import subprocess
import sys
import termios
import time

COMMANDS = ("lift", "guide on", "guide off", "status", "return")
GUIDING_COMMANDS = ("guide off", "status")
HOST = re.compile(r"(?:[A-Za-z0-9_][A-Za-z0-9_.-]*@)?[A-Za-z0-9][A-Za-z0-9.-]*", re.ASCII)
START_TIMEOUT = 15.0  # SSH setup, before the worker issues its first prompt.
PROMPT_TIMEOUT = 2.0  # Local diagnostics only. The worker enforces its own lease.
MAX_LINE = 16384


def _ssh_command(host, *, hardware, return_on_loss, attach):
    if not isinstance(host, str) or not HOST.fullmatch(host):
        raise ValueError("expected an SSH hostname or user@hostname")
    remote = 'cd "$HOME/git/b601-rs-utils" && exec .venv/bin/python -B scripts/hand-guide.py --ssh-worker'
    if hardware:
        remote += " --hardware"
    if attach:
        remote += " --attach"
    else:
        remote += " --return-on-loss" if return_on_loss else " --hold-on-loss"
    return ["ssh", "-T", "-o", "BatchMode=yes", "--", host, remote]


def _prompt(raw, previous_id):
    try:
        prompt = json.loads(raw)
    except ValueError as exc:
        raise ValueError("worker sent invalid JSON") from exc
    prompt_id = prompt.get("id") if isinstance(prompt, dict) else None
    if (type(prompt_id) is not int or prompt_id <= previous_id
            or not isinstance(prompt.get("state"), str)
            or not isinstance(prompt.get("message", ""), str)
            or ("status" in prompt and not isinstance(prompt["status"], dict))):
        raise ValueError("worker sent an invalid or stale prompt")
    return prompt


def _read_operator(fd):
    """Read available input, including EOF and additional canonical TTY lines."""
    data = bytearray()
    # Bound a single pass so a busy input stream cannot monopolize heartbeats.
    for _ in range(16):
        try:
            chunk = os.read(fd, 4096)
        except BlockingIOError:
            return data, False, False
        if not chunk:
            return data, True, False
        data.extend(chunk)
    remaining, _, _ = select.select([fd], [], [], 0.0)
    return data, False, bool(remaining)


def _exchange(operator_fd, worker_out, worker_in):
    tty = os.isatty(operator_fd)
    pending = ""
    partial = False
    previous_id = 0
    state = None
    buffered = b""
    deadline = time.monotonic() + START_TIMEOUT
    while True:
        ready, _, _ = select.select([operator_fd, worker_out], [], [], max(0.0, deadline - time.monotonic()))
        if not ready or time.monotonic() >= deadline:
            raise OSError("timed out waiting for a worker prompt")

        operator_closed = False
        if operator_fd in ready:
            data, operator_closed, more_input = _read_operator(operator_fd)
            if data:
                fresh_line = data.endswith(b"\n") and data.count(b"\n") == 1 and not partial and not more_input
                partial = not data.endswith(b"\n") or more_input
                allowed = GUIDING_COMMANDS if state in ("softening", "guiding") else COMMANDS
                if pending or not fresh_line or state is None:
                    pending = ""
                    print("Discarded queued or incomplete input. Enter one command at a time.", flush=True)
                else:
                    command = data.rstrip(b"\r\n").decode("ascii", errors="replace").lower().strip()
                    if command in allowed:
                        pending = command
                    elif command:
                        print("Commands: " + ", ".join(allowed), flush=True)

        if worker_out in ready:
            chunk = os.read(worker_out, MAX_LINE)
            if not chunk:
                raise OSError("SSH worker closed the connection")
            lines = (buffered + chunk).split(b"\n")
            buffered = lines.pop()
            if len(buffered) >= MAX_LINE or any(len(line) >= MAX_LINE for line in lines):
                raise ValueError("worker sent an oversized prompt")
            for index, line in enumerate(lines):
                prompt = _prompt(line, previous_id)
                previous_id = prompt["id"]
                deadline = time.monotonic() + PROMPT_TIMEOUT
                state_changed = state != prompt["state"]
                finishing_softening = state == "softening" and prompt["state"] == "guiding"
                state = prompt["state"]
                if state_changed:
                    if not finishing_softening or pending != "guide off":
                        pending = ""
                    # Keep a partially typed OFF in the terminal at the end of the fade.
                    # Guiding accepts only OFF and the read-only status query.
                    if tty and not finishing_softening:
                        termios.tcflush(operator_fd, termios.TCIFLUSH)
                if state not in ("disabled", "fault") and not operator_closed:
                    # If several prompts arrived together, use only the newest state.
                    command = pending if index == len(lines) - 1 and not buffered else ""
                    reply = json.dumps({"id": previous_id, "command": command}).encode("ascii") + b"\n"
                    os.write(worker_in, reply)
                    if command:
                        pending = ""
                if state_changed:
                    print(f"State: {state}", flush=True)
                if prompt.get("message"):
                    print(prompt["message"], flush=True)
                if "status" in prompt:
                    print(json.dumps(prompt["status"], sort_keys=True), flush=True)
                if state == "disabled":
                    return 0
                if state == "fault":
                    raise OSError("worker reported a fault")

        if operator_closed:
            raise OSError("operator input closed")


def run(host, *, hardware, return_on_loss, attach):
    """Run a single operator connection. The remote worker owns all motor actions."""
    try:
        args = _ssh_command(host, hardware=hardware, return_on_loss=return_on_loss, attach=attach)
    except ValueError as exc:
        print(exc, file=sys.stderr, flush=True)
        return 2

    try:
        operator_fd = sys.stdin.fileno()
        was_blocking = os.get_blocking(operator_fd)
        os.set_blocking(operator_fd, False)
        try:
            with subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE) as ssh:
                try:
                    os.set_blocking(ssh.stdin.fileno(), False)
                    print("Commands: " + ", ".join(COMMANDS), flush=True)
                    return _exchange(operator_fd, ssh.stdout.fileno(), ssh.stdin.fileno())
                finally:
                    ssh.stdin.close()
                    try:
                        ssh.wait(timeout=0.25)
                    except subprocess.TimeoutExpired:
                        ssh.kill()
        finally:
            os.set_blocking(operator_fd, was_blocking)
    except (ValueError, OSError, KeyboardInterrupt) as exc:
        reason = "interrupted" if isinstance(exc, KeyboardInterrupt) else str(exc)
        if attach:
            recovery = "Check the existing worker's status or its latest result on the robot host."
        elif return_on_loss:
            recovery = ("The worker will attempt a checked return if able. Verify the latest result on "
                        "the robot host. Use --attach only if the worker is still active.")
        else:
            recovery = "Use --attach to check status, then request return once the path is clear."
        print(f"SSH hand-guide session ended ({reason}). The arm state is unconfirmed. "
              f"Keep clear. {recovery}", file=sys.stderr, flush=True)
        return 2
