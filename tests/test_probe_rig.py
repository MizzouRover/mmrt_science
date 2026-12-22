"""Hardware-free checks for the soil probe rig, its commands and the RS485 reader.

    python3 -m unittest discover -s tests -v
"""
import contextlib
import csv
import io
import os
import sys
import tempfile
import threading
import time
import tty
import select
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT / "panorama"), str(ROOT / "weather_bench")]

import capture_link  # noqa: E402
import sensors  # noqa: E402
import soil485  # noqa: E402
import soil_probe  # noqa: E402
from capture_link import FeatherLink, LinkError, MockFeather, commands, pan, probe  # noqa: E402


def quiet(fn, *args, **kw):
    with contextlib.redirect_stdout(io.StringIO()) as out:
        return fn(*args, **kw), out.getvalue()


class Homing(unittest.TestCase):
    def test_true_zero_from_any_start(self):
        for seed in range(6):
            f = MockFeather(seed=seed)
            f.send("PROBE HOME")
            self.assertAlmostEqual(f.probe_true_mm(), probe.MIN_MM, delta=0.01)

    def test_starting_on_the_switch(self):
        f = MockFeather(seed=1)
        f.probe_true_steps = -400
        f.send("PROBE HOME")
        self.assertAlmostEqual(f.probe_true_mm(), probe.MIN_MM, delta=0.01)

    def test_unplugged_switch_pushes_the_top_stop_only_briefly(self):
        f = MockFeather(seed=1)
        f.send("PROBE HOME")
        f.switch_wire_ok = False
        before = f.probe_axis.position
        with self.assertRaisesRegex(LinkError, "NO_SWITCH"):
            f.send("PROBE HOME")
        self.assertLess(before - f.probe_axis.position, 7.1 * probe.STEPS_PER_MM)
        with self.assertRaisesRegex(LinkError, "NOT_HOMED"):
            f.send("PROBE DOWN 50")

    def test_jammed_switch_never_drives_off_the_bottom(self):
        f = MockFeather(seed=1)
        f.switch_jammed = True
        f.probe_true_steps = int(probe.MAX_MM * probe.STEPS_PER_MM)
        with self.assertRaisesRegex(LinkError, "STUCK_ON_SWITCH"):
            f.send("PROBE HOME")
        self.assertGreaterEqual(f.probe_true_mm(), probe.MAX_MM)
        self.assertLess(f.probe_true_mm(), 91)

    def test_retrying_with_a_jammed_switch_does_not_creep_down(self):
        f = MockFeather(seed=1)
        f.switch_jammed = True
        f.probe_true_steps = int(probe.MAX_MM * probe.STEPS_PER_MM)
        for _ in range(4):
            with self.assertRaisesRegex(LinkError, "STUCK_ON_SWITCH"):
                f.send("PROBE HOME")
        self.assertAlmostEqual(f.probe_true_mm(), probe.MAX_MM, delta=0.01)

    def test_stop_at_any_moment_of_homing_really_stops(self):
        """Ask for STOP once, at every point where the axis looks for one."""
        looks, ask_at = [0], [None]

        def should_stop():
            looks[0] += 1
            return looks[0] == ask_at[0]

        def home(n):
            f = MockFeather(seed=1)
            f.probe_true_steps = 900
            f.probe_axis.should_stop = should_stop
            looks[0], ask_at[0] = 0, n
            f.probe_axis.after = 0
            count = f.probe_axis.step_pin.on_change

            def pulse():
                count()
                f.probe_axis.after += ask_at[0] is not None and looks[0] >= ask_at[0]
            f.probe_axis.step_pin.on_change = pulse
            return f.commander.handle("PROBE HOME"), f.probe_axis.after

        reply, _ = home(None)
        self.assertTrue(reply.startswith("OK"))
        for n in range(1, looks[0] + 1):
            reply, steps_after = home(n)
            self.assertIn("STOPPED", reply, n)
            self.assertLessEqual(steps_after, probe.RAMP_STEPS, n)

    def test_dead_motor_is_reported(self):
        f = MockFeather(seed=1)
        f.probe_axis.step_pin.on_change = None       # 12 V off: steps go nowhere
        with self.assertRaisesRegex(LinkError, "NO_SWITCH"):
            f.send("PROBE HOME")

    def test_driver_is_off_after_every_ending(self):
        f = MockFeather(seed=1)
        f.send("PROBE HOME")
        self.assertTrue(f.probe_enable.value)
        f.send("PROBE DOWN 20")
        self.assertTrue(f.probe_enable.value)
        f.switch_wire_ok = False
        with self.assertRaises(LinkError):
            f.send("PROBE HOME")
        self.assertTrue(f.probe_enable.value)


class Moves(unittest.TestCase):
    def setUp(self):
        self.f = MockFeather(seed=2)

    def test_refused_before_home(self):
        before = self.f.probe_true_steps
        with self.assertRaisesRegex(LinkError, "NOT_HOMED"):
            self.f.send("PROBE DOWN 50")
        self.assertEqual(self.f.probe_true_steps, before)

    def test_bad_numbers_never_move_it(self):
        self.f.send("PROBE HOME")
        before = self.f.probe_true_steps
        for bad in ("86", "0", "-5", "nan", "inf", "deep", ""):
            with self.assertRaises(LinkError, msg=bad):
                self.f.send("PROBE DOWN " + bad)
        self.assertEqual(self.f.probe_true_steps, before)

    def test_down_then_partly_up(self):
        self.f.send("PROBE HOME")
        self.assertEqual(self.f.send("PROBE DOWN 85"), "PROBE DOWN 85.00")
        self.assertAlmostEqual(self.f.probe_true_mm(), 85, delta=0.01)
        self.f.send("PROBE DOWN 40")
        self.assertAlmostEqual(self.f.probe_true_mm(), 40, delta=0.01)

    def test_rock_shows_up_as_slip(self):
        self.f.send("PROBE HOME")
        self.f.rock_mm = 50
        self.f.send("PROBE DOWN 80")
        slip = soil_probe.slip_of(self.f.send("PROBE HOME"))
        self.assertAlmostEqual(slip, 30, delta=0.05)

    def test_slip_survives_an_early_switch(self):
        self.f.send("PROBE HOME")
        self.f.rock_mm = 50
        self.f.send("PROBE DOWN 80")
        with self.assertRaisesRegex(LinkError, "SWITCH_EARLY"):
            self.f.send("PROBE DOWN 5")
        with self.assertRaisesRegex(LinkError, "NOT_HOMED"):
            self.f.send("PROBE DOWN 20")
        self.assertAlmostEqual(soil_probe.slip_of(self.f.send("PROBE HOME")), 30, delta=0.05)

    def test_clean_push_has_no_slip(self):
        self.f.send("PROBE HOME")
        self.f.send("PROBE DOWN 80")
        self.assertAlmostEqual(soil_probe.slip_of(self.f.send("PROBE HOME")), 0, delta=0.01)

    def test_pan_commands_still_reach_the_pan(self):
        self.assertEqual(self.f.send("PING"), "PAN v1")
        self.f.send("HOME")
        self.assertEqual(self.f.send("GOTO 36"), "POS 36.00")


class SlowFeather:
    """The real Commander on a fake serial cable, with a probe that takes time to move."""

    def __init__(self):
        self.master, slave = os.openpty()
        tty.setraw(slave)
        self.port = os.ttyname(slave)
        self.board = MockFeather(seed=3)
        self.online = True
        master = self.master

        class Port:
            @property
            def in_waiting(self):
                return 64 if select.select([master], [], [], 0)[0] else 0

            def read(self, n):
                return os.read(master, n)

        self.commander = commands.Commander(
            pan.LineReader(Port()), lambda t: os.write(master, (t + "\n").encode()),
            lambda: self.online, self.board._read_soil)
        self.commander.pan_axis = self.board.axis
        axis = self.commander.probe_axis = self.board.probe_axis

        def stop():
            time.sleep(0.004)            # 0.1 mm takes 4 ms: 80 mm in about 3 s
            return self.commander.should_stop()
        axis.should_stop = stop
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while True:
            self.commander.poll()
            time.sleep(0.001)


class OverTheWire(unittest.TestCase):
    def setUp(self):
        self.far = SlowFeather()
        self.link = FeatherLink(self.far.port)
        self.link.send("PROBE HOME")

    def tearDown(self):
        self.link.close()

    def start_down(self):
        self.link.serial.write(b"PROBE DOWN 80\n")
        time.sleep(0.6)

    def test_stop_in_the_middle(self):
        self.start_down()
        at = float(self.link.send("PROBE STOP").split()[-1])
        self.assertTrue(5 < at < 70, at)
        time.sleep(0.1)
        self.assertAlmostEqual(self.far.board.probe_true_mm(), at, delta=0.01)
        self.assertIn("HOMED", self.link.send("PROBE POS?"))

    def test_other_commands_are_refused_while_moving(self):
        self.start_down()
        with self.assertRaisesRegex(LinkError, "BUSY"):
            self.link.send("GOTO 36")
        with self.assertRaisesRegex(LinkError, "PROBE HOME BUSY"):
            self.link.send("PROBE HOME")
        self.link.send("PROBE STOP")

    def test_lost_computer_stops_the_probe(self):
        self.start_down()
        self.far.online = False
        time.sleep(0.1)
        at = self.far.board.probe_true_mm()
        time.sleep(0.2)
        self.assertEqual(self.far.board.probe_true_mm(), at)
        self.assertLess(at, 70)


class CableTrouble(unittest.TestCase):
    def test_pulled_usb_is_a_link_error(self):
        master, slave = os.openpty()
        tty.setraw(slave)
        link = FeatherLink(os.ttyname(slave))
        os.close(slave)
        os.close(master)
        with self.assertRaisesRegex(LinkError, "Lost the USB"):
            link.send("PING")
        with self.assertRaisesRegex(LinkError, "Can't open"):
            FeatherLink("/dev/not-a-port")

    def test_line_noise_is_not_a_crash(self):
        class Port:
            data = b"\xff\xfe\x80PING\r\n"
            in_waiting = property(lambda self: len(self.data))

            def read(self, n):
                out, self.data = self.data, b""
                return out
        self.assertEqual(pan.LineReader(Port()).poll(), "PING")


class SoilRun(unittest.TestCase):
    def run_once(self, f, tmp):
        return quiet(soil_probe.measure, f, 80, "A", settle_s=0, count=3, gap_s=0, out=Path(tmp) / "soil.csv")

    def test_saves_a_row_and_ends_raised(self):
        with tempfile.TemporaryDirectory() as tmp:
            f = MockFeather(seed=4)
            self.run_once(f, tmp)
            self.run_once(f, tmp)
            with open(Path(tmp) / "soil.csv") as saved:
                rows = list(csv.DictReader(saved))
            self.assertEqual(len(rows), 2)
            self.assertAlmostEqual(float(rows[0]["vwc_pct"]), 7.2, delta=0.05)
            self.assertAlmostEqual(f.probe_true_mm(), probe.MIN_MM, delta=0.01)

    def test_rock_corrects_the_depth(self):
        with tempfile.TemporaryDirectory() as tmp:
            f = MockFeather(seed=4)
            f.rock_mm = 50
            row, text = self.run_once(f, tmp)
            self.assertAlmostEqual(float(row["reached_mm"]), 50, delta=0.1)
            self.assertIn("WARNING", text)

    def break_second_home(self, f, action):
        real, homes = f.send, [0]

        def send(command):
            homes[0] += command == "PROBE HOME"
            if command == "PROBE HOME" and homes[0] == 2:
                action()
            return real(command)
        f.send = send

    def saved(self, tmp):
        with open(Path(tmp) / "soil.csv") as f:
            return list(csv.DictReader(f))

    def test_reading_is_saved_even_if_it_will_not_come_out(self):
        def ctrl_c():
            raise KeyboardInterrupt
        for error, action in ((LinkError, lambda: setattr(f, "switch_wire_ok", False)),
                              (KeyboardInterrupt, ctrl_c)):
            with tempfile.TemporaryDirectory() as tmp:
                f = MockFeather(seed=4)
                self.break_second_home(f, action)
                with self.assertRaises(error):
                    self.run_once(f, tmp)
                row, = self.saved(tmp)
                self.assertEqual(row["reached_mm"], "")         # not checked, so not claimed
                self.assertAlmostEqual(float(row["vwc_pct"]), 7.2, delta=0.05)

    def test_lost_steps_on_the_way_up(self):
        for lost, reached in ((3, "80.0"), (12, "")):          # 12 is too far for the first try
            with tempfile.TemporaryDirectory() as tmp:
                f = MockFeather(seed=4)

                def drop():
                    f.probe_true_steps += lost * 800
                self.break_second_home(f, drop)
                _, text = self.run_once(f, tmp)
                self.assertAlmostEqual(f.probe_true_mm(), probe.MIN_MM, delta=0.01)
                self.assertEqual(self.saved(tmp)[0]["reached_mm"], reached)
                self.assertNotIn("hit something hard", text)

    def test_silent_probe_is_still_pulled_out(self):
        with tempfile.TemporaryDirectory() as tmp:
            f = MockFeather(seed=4)
            f.soil_plugged_in = False
            with self.assertRaisesRegex(LinkError, "never answered"):
                self.run_once(f, tmp)
            self.assertAlmostEqual(f.probe_true_mm(), probe.MIN_MM, delta=0.01)


class FakeUart:
    """Answers like the soil probe, with whatever the test puts in front of the reply."""

    def __init__(self, junk=b"", silent=False):
        self.junk, self.silent, self.out, self.asks = junk, silent, b"", 0

    def reset_input_buffer(self):
        self.out = b""

    def write(self, data):
        self.asks += 1
        assert data == soil485.request(1, 0, 5)
        body = bytes([1, 3, 10]) + bytes([0xFF, 0x38, 0x04, 0xCE, 0, 0, 0, 0, 0x05, 0xDC])
        self.out = b"" if self.silent else self.junk + body + soil485.crc16(body)

    def read(self, n):
        chunk, self.out = self.out[:n], self.out[n:]
        return chunk or None


class SoilReader(unittest.TestCase):
    WANT = {"soilC": -2.0, "vwc": 12.3, "raw": 1500}

    def test_good_reply(self):
        self.assertEqual(soil485.SoilProbe(FakeUart()).read(), self.WANT)

    def test_stray_bytes_in_front(self):
        for junk in (b"\x00", b"\xff\x00", b"\x01", b"\x01\x03"):
            self.assertEqual(soil485.SoilProbe(FakeUart(junk)).read(), self.WANT, junk)

    def test_silent_probe_is_left_alone_for_a_while(self):
        now = [0.0]
        uart = FakeUart(silent=True)
        p = soil485.PatientProbe(soil485.SoilProbe(uart), retry_s=5, clock=lambda: now[0])
        self.assertIsNone(p.read())
        asks = uart.asks
        self.assertIsNone(p.read())
        self.assertEqual(uart.asks, asks)            # didn't wait on it again
        now[0], uart.silent = 6.0, False
        self.assertEqual(p.read(), self.WANT)        # and it comes back by itself

    def test_empty_columns_when_silent(self):
        r = dict(ms=1, tempC=2, rh=3, hPa=4, uvi=5, soil=-1, soilC=None, vwc=None)
        self.assertEqual(sensors.csv_line(r), "1,2.00,3.0,4.00,5.000,-1,,")
        r.update(soilC=18.5, vwc=7.25)
        self.assertTrue(sensors.csv_line(r).endswith(",-1,18.50,7.25"))


class PanCable(unittest.TestCase):
    def test_failed_homing_never_winds_the_camera_cable(self):
        for always, word in ((False, "NO_MAGNET"), (True, "STUCK_ON_MAGNET")):
            f = MockFeather(start_deg=100)
            f.axis.magnet_seen = lambda: always
            before = f.true_steps
            for _ in range(3):
                with self.assertRaisesRegex(LinkError, word):
                    f.send("HOME")
            self.assertEqual(f.true_steps, before)
            self.assertTrue(f.enable.value)              # and the motor is off


class ReplyMatching(unittest.TestCase):
    def test_probe_replies_told_apart(self):
        m = capture_link._matches
        self.assertTrue(m("PROBE STOP", "OK PROBE STOP 41.20"))
        self.assertFalse(m("PROBE STOP", "ERR PROBE DOWN STOPPED 41.20"))
        self.assertFalse(m("HOME", "ERR PROBE HOME BUSY"))
        self.assertFalse(m("PROBE HOME", "OK HOME 0.00"))


class MainProgram(unittest.TestCase):
    """Runs the real code.py against stand-ins for the CircuitPython modules."""

    def run_board(self, commands_in, with_port=True, mast_ok=True):
        from types import ModuleType, SimpleNamespace
        from unittest import mock
        pins = {}

        class Pin:
            def __init__(self, name):
                pins[name] = self
                self.value = name == "A2"              # switch open: pulled up

        class Port:
            connected, write_timeout = True, None
            sent = b""
            inbox = [c.encode() + b"\n" for c in commands_in]

            @property
            def in_waiting(self):
                return len(self.inbox[0]) if self.inbox else 0

            def read(self, n):
                return self.inbox.pop(0)

            def write(self, data):
                Port.sent += data

        class Mast:
            def __init__(self, soil_probe=None):
                if not mast_ok:
                    raise ValueError("no I2C device")
                self.soil_probe = soil_probe

            def read(self):
                p = self.soil_probe.read()
                return dict(ms=1, tempC=2, rh=3, hPa=4, uvi=5, soil=-1, soilC=p["soilC"], vwc=p["vwc"])

        def module(name, **things):
            m = ModuleType(name)
            m.__dict__.update(things)
            return m

        names = "D5 D6 D9 D10 D11 D12 A0 A1 A2 TX RX".split()
        fakes = {
            "board": module("board", **{n: n for n in names}),
            "busio": module("busio", UART=lambda *a, **k: FakeUart()),
            "digitalio": module("digitalio", DigitalInOut=Pin, Direction=SimpleNamespace(OUTPUT=1, INPUT=0),
                                Pull=SimpleNamespace(UP=1)),
            "usb_cdc": module("usb_cdc", data=Port() if with_port else None),
        }
        printed = []

        class Enough(Exception):
            pass

        def fake_print(*args):
            printed.append(" ".join(str(a) for a in args))
            if len(printed) == 4:
                raise Enough

        source = (ROOT / "panorama/feather/code.py").read_text()
        with mock.patch.dict(sys.modules, fakes), mock.patch.object(sensors, "RealSensors", Mast):
            with self.assertRaises(Enough):
                exec(compile(source.replace("RETRY_S = 5.0", "RETRY_S = 0.1"), "code.py", "exec"),
                     {"print": fake_print, "__name__": "__main__"})
        return printed, Port.sent.decode().splitlines(), pins

    def test_weather_and_commands_together(self):
        printed, sent, pins = self.run_board(["PING", "SOIL", "PROBE POS?", "PROBE DOWN 50"])
        self.assertEqual(printed[0], "ms,tempC,rh,hPa,uvi,soil,soilC,vwc")
        self.assertEqual(printed[1], "1,2.00,3.0,4.00,5.000,-1,-2.00,12.30")
        self.assertEqual(sent, ["OK PAN v1", "OK SOIL -2.00 12.30 1500",
                                "OK PROBE POS? 0.00 NOT_HOMED", "ERR PROBE DOWN NOT_HOMED"])
        self.assertTrue(pins["D10"].value and pins["A1"].value)        # both drivers off

    def test_no_mast_sensors_leaves_the_motors_working(self):
        printed, sent, _ = self.run_board(["PING"], mast_ok=False)
        self.assertTrue(printed[1].startswith("# mast sensors not answering"))
        self.assertEqual(sent, ["OK PAN v1"])

    def test_no_data_port_still_switches_both_drivers_off(self):
        printed, _, pins = self.run_board([], with_port=False)
        self.assertIn("motors disabled", printed[1])
        self.assertTrue(pins["D10"].value and pins["A1"].value)


if __name__ == "__main__":
    unittest.main()
