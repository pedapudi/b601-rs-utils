"""Offline SSH-client tests using pipes, a PTY, and a local stand-in for ssh."""
import contextlib
import io
import os
import pty
import subprocess
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import b601_guide_client as client

WORKER_SETUP = """\
import json, os, sys

def prompt(i, state, **extra):
    print(json.dumps(dict(id=i, state=state, **extra)), flush=True)

def expect(i, command=""):
    actual = json.loads(sys.stdin.readline())
    assert actual == dict(id=i, command=command), actual

"""


class GuideClientTests(unittest.TestCase):
    def run_worker(self, code, input_fd, *worker_fds):
        """Execute client.run against a subprocess with no network access."""
        popen = subprocess.Popen

        def local_worker(args, **kwargs):
            self.assertEqual(args[:2], ["ssh", "-T"])
            self.assertEqual(args[-2], "bragg.lan")
            return popen(
                [sys.executable, "-c", WORKER_SETUP + code, *map(str, worker_fds)],
                pass_fds=worker_fds,
                **kwargs,
            )

        output = io.StringIO()
        errors = io.StringIO()
        with os.fdopen(os.dup(input_fd)) as operator, patch.object(sys, "stdin", operator), \
                patch.object(client.subprocess, "Popen", side_effect=local_worker), \
                contextlib.redirect_stdout(output), contextlib.redirect_stderr(errors):
            result = client.run("bragg.lan", hardware=False, return_on_loss=True, attach=False)
            self.assertTrue(os.get_blocking(operator.fileno()))
        return result, output.getvalue(), errors.getvalue()

    def test_remote_command_is_fixed_and_default_is_offline(self):
        args = client._ssh_command("sunil@bragg.lan", hardware=False, return_on_loss=True, attach=False)
        self.assertEqual(args[-2:], [
            "sunil@bragg.lan",
            'cd "$HOME/git/b601-rs-utils" && exec .venv/bin/python -B scripts/hand-guide.py --ssh-worker --return-on-loss',
        ])
        flags = client._ssh_command("bragg.lan", hardware=True, return_on_loss=True, attach=True)
        self.assertTrue(flags[-1].endswith("--ssh-worker --hardware --attach"))
        hold = client._ssh_command("bragg.lan", hardware=True, return_on_loss=False, attach=False)
        self.assertTrue(hold[-1].endswith("--ssh-worker --hardware --hold-on-loss"))
        for invalid in ("-oProxyCommand=oops", "bragg.lan;test", "a b", "a\nb", "", None):
            with self.subTest(host=invalid), self.assertRaises(ValueError):
                client._ssh_command(invalid, hardware=False, return_on_loss=False, attach=False)

    def test_heartbeat_operator_commands_transitions_and_paste(self):
        read_fd, write_fd = os.pipe()
        try:
            result, output, errors = self.run_worker(r"""
operator = int(sys.argv[1])
os.write(operator, b"lift\n")
prompt(1, "idle")
expect(1)
os.write(operator, b"lift\n")
prompt(2, "idle")
expect(2, "lift")
os.write(operator, b"return\n")
prompt(3, "checking")
expect(3)
os.write(operator, b"guide on\nreturn\n")
prompt(4, "checking")
expect(4)
os.write(operator, b"status\n")
prompt(5, "checking", status={"moving": False})
expect(5, "status")
prompt(6, "disabled", message="All drives disabled.")
assert not sys.stdin.readline()
""", read_fd, write_fd)
        finally:
            os.close(read_fd)
            os.close(write_fd)
        self.assertEqual(result, 0, errors)
        self.assertIn('{"moving": false}', output)
        self.assertIn("All drives disabled.", output)

    def test_softening_to_guiding_keeps_off_command_at_transition(self):
        master, terminal = pty.openpty()
        try:
            result, output, errors = self.run_worker(r"""
operator = int(sys.argv[1])
prompt(1, "softening")
expect(1)
os.write(operator, b"guide ")
prompt(2, "guiding")
expect(2)
os.write(operator, b"off\n")
prompt(3, "guiding")
expect(3, "guide off")
prompt(4, "disabled")
""", terminal, master)
        finally:
            os.close(master)
            os.close(terminal)
        self.assertEqual(result, 0, errors)
        self.assertIn("State: guiding", output)

    def test_diagnostic_refuses_lift_allows_quit_and_never_claims_disable(self):
        read_fd, write_fd = os.pipe()
        try:
            result, output, errors = self.run_worker(r"""
operator = int(sys.argv[1])
prompt(1, "diagnostic")
expect(1)
os.write(operator, b"lift\n")
prompt(2, "diagnostic")
expect(2)
os.write(operator, b"quit\n")
prompt(3, "diagnostic")
expect(3, "quit")
prompt(4, "closed")
assert not sys.stdin.readline()
""", read_fd, write_fd)
        finally:
            os.close(read_fd)
            os.close(write_fd)
        self.assertEqual(result, 0, errors)
        self.assertIn("State: closed", output)
        self.assertNotIn("disabled", output)

    def test_operator_eof_sends_no_command(self):
        read_fd, write_fd = os.pipe()
        try:
            os.write(write_fd, b"lift\n")
            os.close(write_fd)
            result, _, errors = self.run_worker(r"""
assert not sys.stdin.readline()
""", read_fd)
        finally:
            os.close(read_fd)
        self.assertEqual(result, 2)
        self.assertIn("operator input closed", errors)
        self.assertIn("arm state is unconfirmed", errors)

    def test_lost_worker_reports_uncertain_state(self):
        read_fd, write_fd = os.pipe()
        try:
            result, _, errors = self.run_worker(r"""
prompt(1, "lifting")
expect(1)
""", read_fd)
        finally:
            os.close(read_fd)
            os.close(write_fd)
        self.assertEqual(result, 2)
        self.assertIn("SSH worker closed", errors)
        self.assertIn("checked return", errors)
        self.assertIn("--attach", errors)
