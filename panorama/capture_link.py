"""
The laptop/Jetson end of the pan protocol: send one command line to the Feather,
get one reply line back. See feather/pan.py for the command list.

Two versions with the same send() method:
- FeatherLink talks to the real board over its USB "data" serial port.
- MockFeather runs feather/pan.py right here, wired to a fake motor, fake
  driver and fake magnet, so the real homing and move logic gets exercised
  without hardware. It also knows the "true" mechanical angle, which the mock
  camera uses to decide what it sees.
"""

import random
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "feather"))
import commands  # noqa: E402  (these three also run on the Feather)
import pan  # noqa: E402
import probe  # noqa: E402

# How long each command may take before we call the Feather unresponsive.
# The probe times are about 3x what the step delays add up to, because the real
# Feather steps slower than the nominal numbers.
TIMEOUTS_S = {"HOME": 30.0, "GOTO": 10.0, "PROBE HOME": 180.0, "PROBE DOWN": 150.0}
DEFAULT_TIMEOUT_S = 2.0

ADAFRUIT_USB_VENDOR = 0x239A


class LinkError(RuntimeError):
    """The Feather didn't answer, or answered with an ERR."""


def find_data_port():
    """
    Find the Feather's data port. With boot.py installed the board shows up as
    two serial ports. CircuitPython names the console's USB interfaces "CDC
    control" / "CDC data" and the second port's "CDC2 control" / "CDC2 data",
    so the word "data" alone matches both; "CDC2" only matches the pan port.
    Returns a port name, or None if it can't tell (then pass --port by hand).
    """
    from serial.tools import list_ports
    feather_ports = [p for p in list_ports.comports() if p.vid == ADAFRUIT_USB_VENDOR]
    for p in feather_ports:
        label = " ".join(str(x) for x in (p.interface, p.description) if x).lower()
        if "cdc2" in label:
            return p.device
    # No label to go on (common on macOS): the data port enumerates second.
    if len(feather_ports) == 2:
        return sorted(p.device for p in feather_ports)[1]
    return None


class FeatherLink:
    def __init__(self, port=None):
        import serial  # pyserial; imported here so the mock runs without it
        port = port or find_data_port()
        if port is None:
            raise LinkError("Can't find the Feather's data port. Is boot.py on the board "
                            "and was it replugged? Or pass --port /dev/ttyACM1 (or similar).")
        self.port_name = port
        # What a pulled USB cable raises. The Mac and Linux sometimes give a plain OSError.
        self._gone = (serial.SerialException, OSError)
        try:
            self.serial = serial.Serial(port, 115200, timeout=0.1)
            self.serial.reset_input_buffer()     # drop anything left over from before
        except self._gone as e:
            raise LinkError(f"Can't open {port}: {e}")

    def send(self, command):
        """Send one command and return the reply text after 'OK '. Raises LinkError on
        ERR, on silence, and when the cable comes out, so callers only catch one thing."""
        try:
            return self._send(command)
        except self._gone as e:
            raise LinkError(f"Lost the USB connection to the Feather during {command!r}: {e}")

    def _send(self, command):
        # Throw out anything still waiting, such as a reply that came in after an
        # earlier command timed out. Otherwise it would be read as this command's
        # answer and every reply after it would be one command behind.
        self.serial.reset_input_buffer()
        self.serial.write((command + "\n").encode())
        timeout = TIMEOUTS_S.get(_name(command), DEFAULT_TIMEOUT_S)
        deadline = time.monotonic() + timeout
        pending = b""
        while time.monotonic() < deadline:
            # readline() gives up after 0.1 s and can hand back half a line, so
            # collect pieces until a whole line (ending in a newline) is in.
            pending += self.serial.readline()
            if not pending.endswith(b"\n"):
                continue
            line, pending = pending.decode("utf-8", "replace").strip(), b""
            if not line:
                continue
            if not _matches(command, line):
                continue        # a late reply to some other command: keep waiting for ours
            return _check(command, line)
        raise LinkError(f"No reply to {command!r} within {timeout:.0f} s")

    def close(self):
        self.serial.close()


# The first word after OK that each command's reply carries (see feather/pan.py).
REPLY_WORD = {"PING": "PAN", "HOME": "HOME", "GOTO": "POS", "POS?": "POS", "OFF": "OFF"}


def _name(command):
    """The command without its number: 'GOTO', or both words for 'PROBE DOWN'."""
    words = command.upper().split()
    return " ".join(words[:2]) if words[0] == "PROBE" else words[0]


def _matches(command, line):
    """Is this reply line the answer to this command, not a late one to another?"""
    words = command.split()
    cmd = words[0].upper()
    parts = line.split()
    if len(parts) < 2:
        return False
    if cmd == "PROBE":                         # both answers name PROBE and the action
        return parts[0] in ("OK", "ERR") and " ".join(parts[1:3]) == _name(command)
    if parts[0] == "ERR":
        return parts[1] == cmd                 # every ERR names the command it answers
    if parts[0] != "OK" or parts[1] != REPLY_WORD.get(cmd, parts[1]):
        return False
    if cmd == "POS?":
        return len(parts) == 4                 # only POS? adds HOMED / NOT_HOMED
    if cmd == "GOTO" and len(parts) != 3:
        return False                           # that's a POS? reply, not ours
    if cmd == "GOTO" and len(words) > 1:
        # An OK POS for a different angle is a late reply to an earlier GOTO.
        try:
            return abs(float(parts[2]) - float(words[1])) <= 0.5
        except ValueError:
            return True                        # let take_frame report the garble
    return True


def _check(command, reply):
    if reply.startswith("OK"):
        return reply[2:].strip()
    raise LinkError(f"Feather refused {command!r}: {reply}")


# ---------------------------------------------------------------------------
# The mock: fake pins on a fake motor with a fake magnet
# ---------------------------------------------------------------------------

class _FakePin:
    def __init__(self, on_change=None):
        self._value = False
        self.on_change = on_change

    @property
    def value(self):
        return self._value

    @value.setter
    def value(self, new):
        rising = new and not self._value
        self._value = new
        if rising and self.on_change:
            self.on_change()


class MockFeather:
    """
    Pretends to be the Feather plus motor. The shaft starts at a random angle,
    the way the real one does at power-up, and only moves when pan.py pulses
    the fake STEP pin with the fake driver enabled.

    The magnet is centred at true angle 0. The fake sensor reads "magnet" within
    HALL_HALF_WIDTH_DEG either side of it, so coming in from the positive side it
    trips HALL_HALF_WIDTH_DEG early, which is the offset pan.py corrects for.
    """

    HALL_HALF_WIDTH_DEG = 3.0

    def __init__(self, start_deg=None, hall_offset_deg=HALL_HALF_WIDTH_DEG, seed=None,
                 realtime=False):
        """realtime=True makes each command take as long as the step timing says,
        so timed checks look like a real run. Off by default to keep tests fast."""
        rng = random.Random(seed)
        self.port_name = "mock"
        self.true_steps = int((start_deg if start_deg is not None
                               else rng.uniform(20, 340)) * pan.STEPS_PER_DEG)
        self.enable = _FakePin()
        self.direction = _FakePin()
        self.step = _FakePin(on_change=self._on_step_pulse)
        self.axis = pan.PanAxis(self.step, self.direction, self.enable,
                                magnet_seen=self._magnet_seen,
                                wait_us=self._wait_us,
                                hall_offset_deg=hall_offset_deg)
        self.pulses = 0

        # The probe rig: true_mm is where the carriage really is below the switch.
        self.probe_true_steps = int(rng.uniform(5, 60) * probe.STEPS_PER_MM)
        self.rock_mm = None            # set this and the probe can't go deeper
        self.switch_wire_ok = True     # False = unplugged: never reads pressed
        self.switch_jammed = False
        self.soil_plugged_in = True
        self.probe_enable = _FakePin()
        self.probe_direction = _FakePin()
        self.probe_axis = probe.ProbeAxis(
            _FakePin(on_change=self._on_probe_pulse), self.probe_direction, self.probe_enable,
            switch_pressed=lambda: self.switch_jammed or (
                self.switch_wire_ok and self.probe_true_mm() <= 0),
            wait_us=self._wait_us)
        self.commander = commands.Commander(None, None, lambda: True, self._read_soil)
        self.commander.pan_axis = self.axis
        self.commander.probe_axis = self.probe_axis
        self.realtime = realtime
        self._owed_us = 0.0          # step waits added up, slept off once per command

    def probe_true_mm(self):
        return self.probe_true_steps / probe.STEPS_PER_MM

    def _on_probe_pulse(self):
        if self.probe_enable.value:                      # driver off: nothing moves
            return
        down = self.probe_direction.value == probe.DOWN_DIR_LEVEL
        if down and self.rock_mm is not None and self.probe_true_mm() >= self.rock_mm:
            return                                       # stalled: a step sent and lost
        if not down and self.probe_true_mm() <= -1.5:
            return                                       # against the top hard stop
        self.probe_true_steps += 1 if down else -1

    def _read_soil(self):
        if not self.soil_plugged_in:
            return None
        vwc = 2.0 + 0.08 * max(0.0, self.probe_true_mm() - 15)    # damper with depth
        return {"soilC": 18.0, "vwc": vwc, "raw": int(1000 + 40 * vwc)}

    def _wait_us(self, us):
        self._owed_us += us

    def _on_step_pulse(self):
        if self.enable.value:          # EN high = driver off = shaft doesn't move
            return
        self.true_steps += 1 if self.direction.value else -1
        self.pulses += 1

    def true_angle(self):
        """Where the camera really points, in degrees from the magnet. Can go negative."""
        return self.true_steps / pan.STEPS_PER_DEG

    def _magnet_seen(self):
        wrapped = (self.true_angle() + 180) % 360 - 180   # -180..180, 0 = on the magnet
        return abs(wrapped) <= self.HALL_HALF_WIDTH_DEG

    def send(self, command):
        self._owed_us = 0.0
        reply = self.commander.handle(command)
        # A touch of delay so the run looks like a real one, or the full step time.
        time.sleep(self._owed_us / 1e6 if self.realtime else 0.02)
        return _check(command, reply or "")

    def close(self):
        pass
