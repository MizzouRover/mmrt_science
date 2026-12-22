"""Hardware-free checks for the pano capture script and the Feather pan code.

Run from the repo root (takes about 10 s):

    python3 -m unittest discover -s tests -v

or from inside panorama/:

    python test_capture.py

Each test sets up one way the real rig could go wrong and checks the code
handles it. A pseudo-terminal (a fake serial cable inside the computer) stands
in for the Feather's USB port, so the real pyserial code path gets exercised.
Needs OpenCV, numpy and pyserial (panorama/requirements.txt).
"""
import contextlib
import io
import os
import select
import sys
import tempfile
import threading
import time
import tty
import unittest
from pathlib import Path
from types import SimpleNamespace

# Works whether this file sits in panorama/ or in tests/ next to it.
HERE = Path(__file__).resolve().parent
for folder in (HERE, HERE.parent / "panorama"):
    if (folder / "capture.py").exists():
        sys.path.insert(0, str(folder))
        break

import numpy as np  # noqa: E402
from serial.tools import list_ports  # noqa: E402

import capture  # noqa: E402
import capture_camera  # noqa: E402
import capture_link  # noqa: E402
from capture_link import FeatherLink, LinkError, MockFeather, pan  # noqa: E402


def quiet(fn, *args):
    """Run fn without its progress printing; return (result, printed text)."""
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        result = fn(*args)
    return result, out.getvalue()


def pano_args(**changes):
    args = dict(mock=True, seed=5, frames=10, heading=None, exposure=None, gain=None,
                wb=None, no_stitch=True, camera=0, port=None)
    args.update(changes)
    return SimpleNamespace(**args)


class FakeFeatherOnPty:
    """A fake Feather at the far end of a pseudo-terminal, running the same
    LineReader + handle_line loop as feather/code.py. `script` lets a test change
    how it answers: delay a reply, split it in two, and so on."""

    def __init__(self, script=None):
        self.master, slave = os.openpty()
        tty.setraw(slave)
        self.port = os.ttyname(slave)
        self.board = MockFeather(seed=3)
        self.script = script or (lambda line, reply, write: write(reply + "\n"))
        master = self.master

        class Port:                       # just the two things LineReader uses
            @property
            def in_waiting(self):
                return 64 if select.select([master], [], [], 0)[0] else 0

            def read(self, n):
                return os.read(master, n)

        self.reader = pan.LineReader(Port())
        threading.Thread(target=self._loop, daemon=True).start()

    def write(self, text):
        os.write(self.master, text.encode())

    def _loop(self):
        while True:
            line = self.reader.poll()
            if line is not None:
                self.script(line, pan.handle_line(self.board.axis, line), self.write)
            time.sleep(0.001)


class Homing(unittest.TestCase):
    def test_finds_zero_from_any_start(self):
        for seed in range(8):
            m = MockFeather(seed=seed)
            m.send("HOME")
            self.assertAlmostEqual(m.true_angle(), 0.0, places=2, msg=f"seed {seed}")

    def test_starting_on_or_just_past_the_magnet(self):
        for start in (1.0, -2.0):
            m = MockFeather(start_deg=start)
            m.send("HOME")
            self.assertAlmostEqual(m.true_angle(), 0.0, places=2)

    def test_missing_magnet_stops_after_about_one_turn(self):
        m = MockFeather(start_deg=100)
        m.axis.magnet_seen = lambda: False
        with self.assertRaisesRegex(LinkError, "NO_MAGNET"):
            m.send("HOME")
        self.assertLess(abs(m.true_angle() - 100), 375)

    def test_stuck_sensor(self):
        m = MockFeather(start_deg=100)
        m.axis.magnet_seen = lambda: True
        with self.assertRaisesRegex(LinkError, "STUCK_ON_MAGNET"):
            m.send("HOME")


class Protocol(unittest.TestCase):
    def test_refusals(self):
        m = MockFeather(seed=1)
        with self.assertRaisesRegex(LinkError, "NOT_HOMED"):
            m.send("GOTO 10")
        m.send("HOME")
        for cmd, err in (("GOTO 400", "RANGE"), ("GOTO abc", "BAD_NUMBER"), ("FOO", "UNKNOWN")):
            with self.assertRaisesRegex(LinkError, err):
                m.send(cmd)

    def test_off_forgets_home(self):
        m = MockFeather(seed=1)
        m.send("HOME")
        m.send("OFF")
        with self.assertRaisesRegex(LinkError, "NOT_HOMED"):
            m.send("GOTO 10")


class PortDetection(unittest.TestCase):
    def ports(self, *interfaces):
        return [SimpleNamespace(vid=0x239A, device=f"/dev/ttyACM{i}", interface=name, description="")
                for i, name in enumerate(interfaces)]

    def detect(self, *interfaces):
        real = list_ports.comports
        list_ports.comports = lambda: self.ports(*interfaces)
        try:
            return capture_link.find_data_port()
        finally:
            list_ports.comports = real

    def test_skips_the_console(self):
        self.assertEqual(self.detect("CircuitPython CDC data", "CircuitPython CDC2 data"), "/dev/ttyACM1")

    def test_finds_cdc2_listed_first(self):
        self.assertEqual(self.detect("CircuitPython CDC2 control", "CircuitPython CDC control"), "/dev/ttyACM0")

    def test_falls_back_to_second_port(self):
        self.assertEqual(self.detect(None, None), "/dev/ttyACM1")


class SerialLink(unittest.TestCase):
    def test_real_link_moves_the_motor(self):
        feather = FakeFeatherOnPty()
        link = FeatherLink(feather.port)
        self.assertEqual(link.send("PING"), "PAN v1")
        link.send("HOME")
        self.assertEqual(link.send("GOTO 36"), "POS 36.00")
        self.assertAlmostEqual(feather.board.true_angle(), 36.0, places=2)

    def test_late_reply_does_not_shift_later_replies(self):
        def late_first_goto(line, reply, write):
            if line.startswith("GOTO") and not getattr(late_first_goto, "done", False):
                late_first_goto.done = True
                threading.Timer(1.0, write, [reply + "\n"]).start()   # well after the timeout
            else:
                write(reply + "\n")

        old = capture_link.TIMEOUTS_S["GOTO"]
        capture_link.TIMEOUTS_S["GOTO"] = 0.3
        try:
            link = FeatherLink(FakeFeatherOnPty(late_first_goto).port)
            link.send("HOME")
            with self.assertRaises(LinkError):
                link.send("GOTO 36")
            time.sleep(1.2)                      # the stale "OK POS 36.00" lands now
            self.assertTrue(link.send("POS?").endswith("HOMED"))
            self.assertEqual(link.send("OFF"), "OFF")
        finally:
            capture_link.TIMEOUTS_S["GOTO"] = old

    def test_split_reply_is_joined(self):
        def split_reply(line, reply, write):
            write(reply[:5])
            threading.Timer(0.25, write, [reply[5:] + "\n"]).start()   # > readline's 0.1 s

        link = FeatherLink(FakeFeatherOnPty(split_reply).port)
        link.send("HOME")
        self.assertEqual(link.send("GOTO 36"), "POS 36.00")


class PanoRun(unittest.TestCase):
    def setUp(self):
        self.old = capture.CAPTURE_ROOT, capture.SETTLE_S
        capture.CAPTURE_ROOT = Path(tempfile.mkdtemp(prefix="capture_test_"))
        capture.SETTLE_S = 0

    def tearDown(self):
        capture.CAPTURE_ROOT, capture.SETTLE_S = self.old

    def test_ten_frames_and_records(self):
        code, _ = quiet(capture.run_pano, pano_args(heading=270))
        self.assertEqual(code, 0)
        run = next(capture.CAPTURE_ROOT.iterdir())
        self.assertEqual(len(list((run / "frames").glob("*.jpg"))), 10)
        rows = (run / "manifest.csv").read_text().splitlines()
        self.assertEqual(len(rows), 11)
        self.assertIn(",324.00,234.0,", rows[-1])     # pan 324, heading (270 + 324) % 360

    def test_failed_home_still_switches_motor_off(self):
        real_open, held = capture.open_hardware, {}

        def dead_magnet(a, want_link=True, ring=None):
            cam, lnk = real_open(a, want_link, ring)
            lnk.axis.magnet_seen = lambda: False
            lnk.axis.enable()                      # motor powered when the failure hits
            held["link"] = lnk
            return cam, lnk

        capture.open_hardware = dead_magnet
        try:
            with self.assertRaises(LinkError):
                quiet(capture.run_pano, pano_args())
        finally:
            capture.open_hardware = real_open
        self.assertTrue(held["link"].enable.value)   # EN high = driver off

    def test_forty_frames_stay_inside_travel(self):
        code, _ = quiet(capture.run_pano, pano_args(frames=40, seed=2))
        self.assertEqual(code, 0)

    def test_same_second_runs_get_separate_folders(self):
        self.assertNotEqual(capture.make_run_folder(), capture.make_run_folder())


class ReplyMatching(unittest.TestCase):
    """A reply that arrives late must never be read as the answer to a newer command."""

    def test_goto_wants_its_own_angle(self):
        self.assertTrue(capture_link._matches("GOTO 36.00", "OK POS 36.00"))
        self.assertFalse(capture_link._matches("GOTO 0", "OK POS 324.00"))

    def test_goto_and_pos_replies_told_apart(self):
        self.assertFalse(capture_link._matches("POS?", "OK POS 36.00"))
        self.assertFalse(capture_link._matches("GOTO 36", "OK POS 36.00 HOMED"))
        self.assertTrue(capture_link._matches("POS?", "OK POS 36.00 HOMED"))

    def test_errors_name_their_command(self):
        self.assertTrue(capture_link._matches("GOTO 10", "ERR GOTO NOT_HOMED"))
        self.assertFalse(capture_link._matches("OFF", "ERR GOTO NOT_HOMED"))
        self.assertTrue(capture_link._matches("FOO", "ERR FOO UNKNOWN"))


class MotorCheck(unittest.TestCase):
    def test_check_over_real_serial_ends_parked_and_off(self):
        feather = FakeFeatherOnPty()
        args = SimpleNamespace(mock=False, port=feather.port, homes=2, seed=None)
        code, printed = quiet(capture.run_check, args)
        self.assertEqual(code, 0)
        self.assertIn("POS 0.00 HOMED", printed)
        self.assertAlmostEqual(feather.board.true_angle(), 0.0, places=2)
        self.assertTrue(feather.board.enable.value)       # EN high = driver off

    def test_planned_time_matches_the_ramp(self):
        # 36 deg = 160 steps: 80 speeding up + 80 slowing down, all ramp, no cruise.
        steps = round(36 * pan.STEPS_PER_DEG)
        self.assertEqual(steps, 160)
        ramp_avg_us = (pan.START_DELAY_US + pan.CRUISE_DELAY_US) / 2
        self.assertAlmostEqual(capture.planned_move_s(36), steps * ramp_avg_us / 1e6, delta=0.01)
        self.assertEqual(capture.planned_move_s(0), 0)


class CameraLock(unittest.TestCase):
    def controls(self):
        ctl = capture_camera._V4l2Controls.__new__(capture_camera._V4l2Controls)
        ctl.ctrl = {k: v[0] for k, v in capture_camera._V4l2Controls.NAMES.items()}
        ctl.calls = []
        ctl._run = lambda *a: ctl.calls.append(a[0]) or "x: 0"
        return ctl

    def test_no_values_leaves_auto_on(self):
        ctl = self.controls()
        ctl.lock({"exposure": None, "gain": None, "wb": None})
        self.assertFalse([c for c in ctl.calls if c.startswith("--set")])

    def test_manual_mode_set_before_values(self):
        ctl = self.controls()
        ctl.lock({"exposure": 90, "gain": 0, "wb": 4600})
        sets = [c for c in ctl.calls if c.startswith("--set")]
        self.assertEqual(sets[:2], ["--set-ctrl=auto_exposure=1", "--set-ctrl=exposure_time_absolute=90"])

    class RoundingCamera:
        def unlock(self): pass
        def settle_auto(self): pass
        def read_settings(self): return {"exposure": 90, "gain": 0, "wb": 4637}
        def fresh_frame(self): return np.full((30, 40, 3), 120, np.uint8)
        def lock(self, s): return {"exposure": s["exposure"], "gain": s["gain"], "wb": round(s["wb"], -2)}

    class StubLink:
        def send(self, cmd): return "POS 0.00"

    def test_rounding_is_not_a_failed_lock(self):
        _, printed = quiet(capture.meter_and_lock, self.RoundingCamera(), self.StubLink(), {})
        self.assertNotIn("WARNING", printed)

    def test_real_mismatch_is_reported(self):
        class Stuck(self.RoundingCamera):
            def lock(self, s): return {"exposure": 400, "gain": 0, "wb": 4600}
        _, printed = quiet(capture.meter_and_lock, Stuck(), self.StubLink(), {})
        self.assertIn("WARNING", printed)


class StaleExposureReadback(unittest.TestCase):
    """Many USB cameras report a stored manual exposure while auto is on."""

    def test_pano_tunes_by_brightness_instead_of_locking_the_stale_value(self):
        link = MockFeather(seed=4)
        link.send("HOME")
        cam = capture_camera.MockCamera(link.true_angle, reports_auto=False)
        actual, printed = quiet(capture.meter_and_lock, cam, link, {})
        self.assertIn("Tuning by frame brightness", printed)
        self.assertNotEqual(actual["exposure"], capture_camera.MockCamera.STALE_EXPOSURE)
        # Locked frames should now be about as bright as auto made them.
        cam.unlock()
        auto = []
        for angle in capture.METER_ANGLES:
            link.send(f"GOTO {angle}")
            auto.append(capture.mean_brightness(cam.fresh_frame()))
        cam.lock(actual)
        locked = []
        for angle in capture.METER_ANGLES:
            link.send(f"GOTO {angle}")
            locked.append(capture.mean_brightness(cam.fresh_frame()))
        target, got = sorted(auto)[1:3], sorted(locked)[1:3]
        self.assertAlmostEqual(sum(got) / 2, sum(target) / 2, delta=0.1 * sum(target) / 2)

    def test_honest_camera_skips_tuning(self):
        link = MockFeather(seed=4)
        link.send("HOME")
        cam = capture_camera.MockCamera(link.true_angle)
        _, printed = quiet(capture.meter_and_lock, cam, link, {})
        self.assertNotIn("Tuning", printed)


class SetupFailures(unittest.TestCase):
    def test_manual_flags_reported_when_lock_impossible(self):
        class NoControls:
            def unlock(self): pass
            def settle_auto(self): pass
            def read_settings(self): return None
        _, printed = quiet(capture.meter_and_lock, NoControls(), CameraLock.StubLink(), {"exposure": 300})
        self.assertIn("--exposure ignored", printed)

    def test_link_closed_when_camera_fails(self):
        closed = []

        class StubFeather:
            def __init__(self, port): pass
            def close(self): closed.append(True)

        def broken_camera(index):
            raise capture_camera.CameraError("no camera")

        real = capture.FeatherLink, capture.UvcCamera
        capture.FeatherLink, capture.UvcCamera = StubFeather, broken_camera
        try:
            with self.assertRaises(capture_camera.CameraError):
                capture.open_hardware(pano_args(mock=False))
        finally:
            capture.FeatherLink, capture.UvcCamera = real
        self.assertEqual(closed, [True])


class UsbPulled(unittest.TestCase):
    def test_frames_taken_so_far_keep_their_manifest(self):
        gotos = [0]

        def script(line, reply, write):
            gotos[0] += line.startswith("GOTO")
            if gotos[0] == 9:                       # 4 metering moves, then 4 frames
                os.close(far.master)                # the cable comes out
                raise SystemExit                    # and this fake board is gone
            write(reply + "\n")
        far = FakeFeatherOnPty(script)
        old = capture.CAPTURE_ROOT, capture.SETTLE_S, capture.open_hardware
        with tempfile.TemporaryDirectory() as tmp:
            capture.CAPTURE_ROOT, capture.SETTLE_S = Path(tmp), 0
            capture.open_hardware = lambda args: (
                capture_camera.MockCamera(angle_source=far.board.true_angle, ring_source=None),
                FeatherLink(far.port))
            try:
                with self.assertRaisesRegex(LinkError, "Lost the USB|No reply"):
                    quiet(capture.run_pano, pano_args())
                rows = next(Path(tmp).iterdir()).joinpath("manifest.csv").read_text().splitlines()
            finally:
                capture.CAPTURE_ROOT, capture.SETTLE_S, capture.open_hardware = old
        self.assertEqual(len(rows), 1 + 4)


class FocusMetric(unittest.TestCase):
    def test_bad_frame_is_skipped(self):
        self.assertIsNone(capture.sharpness_kb(np.zeros((2, 2, 3), np.uint8)))

    def test_sharper_is_bigger(self):
        def kb(ring):
            cam = capture_camera.MockCamera(lambda: 100, lambda: ring)
            cam.lock({"exposure": 100})
            return capture.sharpness_kb(cam.fresh_frame())
        with contextlib.redirect_stdout(io.StringIO()):
            sharp, soft = kb(capture_camera.MockCamera.TRUE_FOCUS), kb(0.2)
        self.assertGreater(sharp, soft * 1.5)


if __name__ == "__main__":
    unittest.main(verbosity=2)
