import contextlib
import importlib.util
import io
from pathlib import Path
import shutil
import subprocess
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"


def load_script(filename):
    spec = importlib.util.spec_from_file_location(filename, SCRIPTS / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


fh = load_script("follow-hand.py")


def load_3d_script():
    with patch.dict(sys.modules, {name: MagicMock() for name in (
        "mujoco", "numpy", "viser", "viser.extras", "yourdfpy",
    )}):
        return load_script("sim-follow-hand-3d.py")


class SimulationIsolationTests(unittest.TestCase):
    def invoke(self, main, *flags):
        with (
            patch.object(sys, "argv", ["test", "--mode", "external", *flags]),
            contextlib.redirect_stdout(io.StringIO()),
            contextlib.redirect_stderr(io.StringIO()),
        ):
            main()

    def test_web_mode_requires_explicit_hardware_opt_in(self):
        with (
            patch.object(fh, "VisionThread"),
            patch.object(fh, "WebPreviewServer"),
            patch.object(fh, "run_unified", return_value=[]) as run,
            patch.object(fh, "connect_real_bus") as connect,
        ):
            for flags in ([], ["--sim"], ["--allow-hardware"], ["--allow-hardware", "--auto-arm"]):
                with self.subTest(flags=flags):
                    self.invoke(fh.main, "--web-preview", "8080", *flags)
                    enabled = "--allow-hardware" in flags
                    self.assertEqual(run.call_args.args[1] is not None, enabled)
                    ctrl = run.call_args.kwargs["ctrl"]
                    self.assertEqual(ctrl.allow_hardware, enabled)
                    self.assertEqual(ctrl.consume_arm(), "--auto-arm" in flags)
            connect.assert_not_called()

    def test_cli_dry_run_and_default_mode_never_connect(self):
        with (
            patch.object(fh, "VisionThread"),
            patch.object(fh, "WebPreviewServer"),
            patch.object(fh, "run", return_value=[]) as run,
            patch.object(fh, "connect_real_bus") as connect,
        ):
            for flags in ([], ["--sim"], ["--dry-run"], ["--dry-run", "--web-preview", "8080"]):
                with self.subTest(flags=flags):
                    self.invoke(fh.main, *flags)
                    if "--dry-run" in flags:
                        self.assertIsNone(run.call_args.args[0])
                    else:
                        self.assertIsInstance(run.call_args.args[0], fh.SimBus)
                    ctrl = run.call_args.kwargs["ctrl"]
                    ctrl.request_arm()
                    self.assertFalse(ctrl.consume_arm())
            connect.assert_not_called()

    def test_conflicting_cli_flags_stop_before_opening_resources(self):
        with patch.object(fh, "VisionThread") as camera, patch.object(fh, "connect_real_bus") as connect:
            for flags in (["--max-err-deg", "nan"], ["--move-s", "0"], ["--max-wrist-speed", "inf"],
                          ["--gripper-kp", "-1"], ["--auto-arm"], ["--allow-hardware", "--sim"], ["--allow-hardware", "--dry-run"]):
                with self.subTest(flags=flags):
                    with self.assertRaises(SystemExit) as error:
                        self.invoke(fh.main, *flags)
                    self.assertEqual(error.exception.code, 2)
            camera.assert_not_called()
            connect.assert_not_called()

    def test_3d_entry_point_provides_no_real_factory_in_simulation_modes(self):
        sim3d = load_3d_script()
        with (
            patch.object(sim3d, "ensure_urdf"),
            patch.object(sim3d, "MuJoCoBus"),
            patch.object(sim3d, "ViserScene"),
            patch.object(sim3d.fh, "VisionThread"),
            patch.object(sim3d.fh, "run_unified", return_value=[]) as run,
            patch.object(sim3d.fh, "connect_real_bus") as connect,
        ):
            for flags in ([], ["--sim"], ["--dry-run"], ["--scripted"], ["--allow-hardware"]):
                with self.subTest(flags=flags):
                    self.invoke(sim3d.main, *flags)
                    enabled = "--allow-hardware" in flags
                    self.assertEqual(run.call_args.args[1] is not None, enabled)
                    ctrl = run.call_args.kwargs["ctrl"]
                    ctrl.request_arm()
                    self.assertEqual(ctrl.consume_arm(), enabled)
            with self.assertRaises(SystemExit) as error:
                self.invoke(sim3d.main, "--scripted", "--allow-hardware")
            self.assertEqual(error.exception.code, 2)
            connect.assert_not_called()

    def test_simulation_preview_omits_arm_controls_and_rejects_posts(self):
        ctrl = fh.ArmControl(start_armed=True)
        preview = fh.WebPreviewServer(8080, ctrl=ctrl)
        with patch.object(fh.http.server.HTTPServer, "__init__", return_value=None) as start_server:
            with patch.object(fh.threading, "Thread"):
                preview.start()
        address, handler_cls = start_server.call_args.args
        self.assertEqual(address, ("127.0.0.1", 8080))

        handler = object.__new__(handler_cls)
        handler.wfile = io.BytesIO()
        handler.headers = {"X-Arm-Control": "1"}
        with (
            patch.object(handler, "send_response") as status,
            patch.object(handler, "send_header"),
            patch.object(handler, "end_headers"),
        ):
            handler.path = "/"
            handler.do_GET()
            self.assertNotIn(b'id="btn-arm"', handler.wfile.getvalue())
            self.assertNotIn(b'id="btn-disarm"', handler.wfile.getvalue())
            for path in ("/api/arm", "/api/disarm"):
                handler.path = path
                handler.do_POST()
                status.assert_called_with(403)
            handler.path = "/api/pause"
            handler.do_POST()
            status.assert_called_with(200)
            self.assertTrue(ctrl.paused)
            self.assertFalse(ctrl.consume_arm())

            preview.ctrl = fh.ArmControl(allow_hardware=True)
            preview.show_hardware = True
            handler.headers = {}
            handler.path = "/api/arm"
            handler.do_POST()
            status.assert_called_with(403)
            self.assertFalse(preview.ctrl.consume_arm())
            handler.headers = {"X-Arm-Control": "1"}
            handler.path = "/"
            handler.do_GET()
            self.assertIn(b'id="btn-arm"', handler.wfile.getvalue())
            handler.path = "/api/arm"
            handler.do_POST()
            status.assert_called_with(200)
            self.assertTrue(preview.ctrl.consume_arm())

    def test_3d_faulted_status_disables_hardware_buttons_and_shows_error(self):
        sim3d = load_3d_script()
        scene = object.__new__(sim3d.ViserScene)
        scene.a = SimpleNamespace(iface="can0")
        scene.ctrl = sim3d.fh.ArmControl(allow_hardware=True)
        scene._mode_caption = ""
        scene._last_sim_st = scene._last_real_st = scene._last_err = None
        scene.gui_status_html = SimpleNamespace()
        scene.gui_cam_bar = SimpleNamespace()
        scene.btn_arm = SimpleNamespace()
        scene.btn_disarm = SimpleNamespace()
        scene.ghost_urdf = SimpleNamespace()
        scene.sync_status({
            "sim_state": "tracking", "real_state": "faulted", "real_error": "J1 <no reply>",
        }, force=True)

        self.assertTrue(scene.btn_arm.visible and scene.btn_arm.disabled)
        self.assertTrue(scene.btn_disarm.visible and scene.btn_disarm.disabled)
        self.assertIn("faulted", scene.gui_status_html.content)
        self.assertIn("J1 &lt;no reply&gt;", scene.gui_status_html.content)
        self.assertIn("#f87171", scene.gui_status_html.content)

    @unittest.skipUnless(shutil.which("node"), "the MJPEG preview script test needs Node.js")
    def test_mjpeg_faulted_status_disables_hardware_buttons_and_shows_error(self):
        script = fh.WebPreviewServer._INDEX_HTML.decode().split("<script>")[1].split("</script>")[0]
        browser = """
const assert = require("node:assert/strict");
const elements = {};
const document = {
  getElementById(id) {
    return elements[id] ||= {style: {}};
  }
};
const fetch = async () => ({json: async () => ({
  sim_state: "tracking", real_state: "faulted", real_error: "J1 no reply"
})});
const setInterval = () => {};
"""
        checks = """
poll().then(() => {
  for (const id of ["btn-arm", "btn-disarm"]) {
    assert.equal(elements[id].disabled, true);
    assert.equal(elements[id].style.display, "inline-block");
  }
  assert.equal(elements["hw-txt"].textContent, "faulted");
  assert.equal(elements["hw-dot"].className, "dot faulted");
  assert.equal(elements.err.textContent, "J1 no reply");
  assert.equal(elements.err.style.display, "block");
});
"""
        result = subprocess.run(["node"], input=browser + script + checks, text=True, capture_output=True)
        self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
