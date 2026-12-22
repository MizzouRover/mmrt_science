"""
Pan stepper control for the pano camera. Runs on the weather box Feather RP2040
(CircuitPython) and, unchanged, on a laptop inside the mock Feather.

Hardware: TMC2209 driver in STEP/DIR mode -> 17HS08 stepper -> B0280 camera on
the shaft. A US5881 hall sensor sees a magnet on the turning part and marks zero.

Why one file serves both places: nothing in here touches `board` or
`digitalio` directly. The pins come in from outside (code.py hands it real pins,
the mock hands it fake ones), so the homing and move logic that gets tested on
the laptop is the exact logic that runs on the board.

The command protocol (one line in, exactly one line back):

    PING          -> OK PAN v1
    HOME          -> OK HOME 0.00          or ERR HOME NO_MAGNET / ERR HOME STUCK_ON_MAGNET
    GOTO 36.0     -> OK POS 36.00          or ERR GOTO NOT_HOMED / RANGE 0-350 / BAD_NUMBER
    POS?          -> OK POS 36.00 HOMED    (or NOT_HOMED)
    OFF           -> OK OFF                (driver off, motor limp and cool; HOME again before GOTO)
    anything else -> ERR <what it got> UNKNOWN

Every ERR names the command it answers, so a late error from an earlier
command can't be mistaken for an error on the current one.
"""

import time

PROTOCOL = "PAN v1"

# Motor and driver. The 17HS08 takes 200 full steps per turn. The TMC2209 with
# MS1 and MS2 both tied low splits each one into 8 microsteps.
FULL_STEPS_PER_REV = 200
MICROSTEPS = 8
STEPS_PER_REV = FULL_STEPS_PER_REV * MICROSTEPS      # 1600, so 0.225 deg per step
STEPS_PER_DEG = STEPS_PER_REV / 360.0

# Allowed travel. The camera's USB cable hangs outside the tube and wraps around it
# as the camera turns (no slip ring), so the camera never goes past MAX_DEG. A pan from 0 to 324 plus a return
# to 0 never wraps the cable more than one turn.
MIN_DEG = 0.0
MAX_DEG = 350.0

# Speeds, as the wait between STEP pulses in microseconds. Smaller = faster.
# A move starts slow, speeds up over RAMP_STEPS, and slows down again at the end,
# so the camera doesn't jerk and the motor doesn't skip steps.
START_DELAY_US = 2500     # about 0.14 rev/s, the gentle start and finish
CRUISE_DELAY_US = 700     # about 0.9 rev/s, top speed
RAMP_STEPS = 80
HOME_DELAY_US = 3000      # homing creeps so it stops right where the sensor trips

# Homing.
HOME_DIRECTION = -1               # always approach the magnet from the same side
HOME_SEARCH_REVS = 1.03           # give up after this much turning with no magnet. Just over
                                  # one turn: enough to find it from anywhere, and a missing
                                  # magnet can't wind the cable much past a full turn.
BACK_OFF_MAX_DEG = 60             # if we start on the magnet, step off at most this far
BACK_OFF_EXTRA_DEG = 5            # and keep going this much past where it goes quiet
# The sensor trips a few degrees before the magnet is centred over it. Measure
# this once on the real rig: HOME, then nudge with small GOTOs until the magnet
# sits dead centre over the sensor, and put that angle here. 0 until measured.
HALL_OFFSET_DEG = 0.0


def busy_wait_us(us):
    """Wait a short time accurately. time.sleep() on the Feather only resolves
    about a millisecond, which is too coarse for step timing, so spin on the
    nanosecond clock instead."""
    end = time.monotonic_ns() + int(us * 1000)
    while time.monotonic_ns() < end:
        pass


class PanAxis:
    """
    One stepper axis with a hall-sensor zero.

    step_pin, dir_pin, enable_pin: objects with a writable .value (True/False).
    magnet_seen: a function that returns True while the sensor sees the magnet.
    wait_us: a function that waits that many microseconds (the mock passes one
    that doesn't actually wait, so a laptop test runs instantly).
    """

    def __init__(self, step_pin, dir_pin, enable_pin, magnet_seen,
                 wait_us=busy_wait_us, hall_offset_deg=HALL_OFFSET_DEG):
        self.step_pin = step_pin
        self.dir_pin = dir_pin
        self.enable_pin = enable_pin
        self.magnet_seen = magnet_seen
        self.wait_us = wait_us
        self.hall_offset_deg = hall_offset_deg
        self.position = 0          # in microsteps from zero; only meaningful once homed
        self.homed = False
        self.disable()

    # ---- driver power -------------------------------------------------------
    def enable(self):
        self.enable_pin.value = False     # TMC2209 EN is active LOW: low = motor on

    def disable(self):
        self.enable_pin.value = True

    # ---- the lowest level: one microstep ------------------------------------
    def _step(self, direction, delay_us):
        """Turn one microstep. direction is +1 or -1."""
        self.dir_pin.value = direction > 0
        self.step_pin.value = True
        self.wait_us(2)                    # TMC2209 needs ~100 ns high; 2 us is plenty
        self.step_pin.value = False
        self.wait_us(delay_us)
        self.position += direction

    # ---- moves ---------------------------------------------------------------
    def _move_steps(self, count, direction):
        """Move `count` steps with a speed ramp at both ends (a trapezoid profile)."""
        for i in range(count):
            # How far are we from the nearer end of the move? Close to either end = slow.
            from_end = min(i, count - 1 - i)
            if from_end >= RAMP_STEPS:
                delay = CRUISE_DELAY_US
            else:
                fraction = from_end / RAMP_STEPS
                delay = START_DELAY_US - (START_DELAY_US - CRUISE_DELAY_US) * fraction
            self._step(direction, delay)

    def goto(self, degrees):
        """Move to an absolute angle. Returns the angle it actually landed on."""
        target = int(round(degrees * STEPS_PER_DEG))
        delta = target - self.position
        if delta:
            self.enable()
            self._move_steps(abs(delta), 1 if delta > 0 else -1)
        return self.angle()

    def _unwind(self, steps, direction):
        """Undo a failed search, then switch off. Without this, every retry would
        wrap the camera cable one more turn the same way."""
        self._move_steps(steps, direction)
        self.disable()

    def angle(self):
        return self.position / STEPS_PER_DEG

    def home(self):
        """
        Find zero. Returns None on success, or an error word.

        1. If we're already sitting on the magnet, step off it (away from the
           homing direction) so the real search always comes in from one side.
        2. Creep in HOME_DIRECTION until the sensor trips.
        3. The trip point is HALL_OFFSET_DEG short of the true centre: record
           that, then move to 0.
        """
        self.enable()
        self.homed = False

        if self.magnet_seen():
            limit = int(BACK_OFF_MAX_DEG * STEPS_PER_DEG)
            steps = 0
            while self.magnet_seen():
                if steps >= limit:
                    self._unwind(steps, HOME_DIRECTION)
                    return "STUCK_ON_MAGNET"   # sensor always on: wiring or a stray magnet
                self._step(-HOME_DIRECTION, HOME_DELAY_US)
                steps += 1
            for _ in range(int(BACK_OFF_EXTRA_DEG * STEPS_PER_DEG)):
                self._step(-HOME_DIRECTION, HOME_DELAY_US)

        limit = int(HOME_SEARCH_REVS * STEPS_PER_REV)
        steps = 0
        while not self.magnet_seen():
            if steps >= limit:
                self._unwind(steps, -HOME_DIRECTION)
                return "NO_MAGNET"             # magnet fell off or sensor unplugged
            self._step(HOME_DIRECTION, HOME_DELAY_US)
            steps += 1

        # We're at the trip point, which sits hall_offset_deg on the approach side
        # of true zero. Approach is from the positive side when HOME_DIRECTION is -1.
        self.position = int(round(-HOME_DIRECTION * self.hall_offset_deg * STEPS_PER_DEG))
        self.homed = True
        self.goto(0)
        return None


def handle_line(axis, line):
    """Take one command line, do it, and return the one reply line."""
    words = line.strip().upper().split()
    if not words:
        return None                            # blank line: say nothing
    cmd = words[0]

    if cmd == "PING":
        return "OK " + PROTOCOL

    if cmd == "HOME":
        error = axis.home()
        return "ERR HOME " + error if error else "OK HOME %.2f" % axis.angle()

    if cmd == "GOTO":
        if not axis.homed:
            return "ERR GOTO NOT_HOMED"
        try:
            deg = float(words[1])
        except (IndexError, ValueError):
            return "ERR GOTO BAD_NUMBER"
        if not MIN_DEG <= deg <= MAX_DEG:
            return "ERR GOTO RANGE %.0f-%.0f" % (MIN_DEG, MAX_DEG)
        return "OK POS %.2f" % axis.goto(deg)

    if cmd == "POS?":
        return "OK POS %.2f %s" % (axis.angle(), "HOMED" if axis.homed else "NOT_HOMED")

    if cmd == "OFF":
        # A limp motor can be turned by hand or wind, so the step count can no
        # longer be trusted: require a fresh HOME before the next GOTO.
        axis.disable()
        axis.homed = False
        return "OK OFF"

    return "ERR " + cmd + " UNKNOWN"


class LineReader:
    """
    Collects bytes from a serial port into whole lines without ever waiting.
    The Feather's main loop calls poll() between sensor readings, so the
    weather CSV keeps flowing while no command is in progress.
    """

    def __init__(self, port):
        self.port = port
        self.buffer = b""

    def poll(self):
        """Return one finished line (as text) if there is one, else None."""
        waiting = self.port.in_waiting
        if waiting:
            self.buffer += self.port.read(waiting)
        if b"\n" in self.buffer:
            line, self.buffer = self.buffer.split(b"\n", 1)
            # Plain letters only. Not decode(): line noise that isn't valid text could
            # raise an error there on the Feather and stop the whole program.
            return "".join(chr(b) for b in line if 32 <= b < 127)
        if len(self.buffer) > 200:             # garbage with no newline: drop it
            self.buffer = b""
        return None


def make_board_axis():
    """Build a PanAxis on the real Feather pins. Only called on the board."""
    import board
    import digitalio

    # Pin plan (D5 is taken by the RS485 direction line in soil485.py).
    STEP_PIN = board.D6
    DIR_PIN = board.D9
    ENABLE_PIN = board.D10
    HALL_PIN = board.D11

    def output(pin):
        io = digitalio.DigitalInOut(pin)
        io.direction = digitalio.Direction.OUTPUT
        return io

    hall = digitalio.DigitalInOut(HALL_PIN)
    hall.direction = digitalio.Direction.INPUT
    hall.pull = digitalio.Pull.UP           # US5881 output is open drain: pulled up to 3.3 V here

    # The US5881 pulls its output LOW when it sees a south pole, so magnet = not value.
    return PanAxis(output(STEP_PIN), output(DIR_PIN), output(ENABLE_PIN),
                   magnet_seen=lambda: not hall.value)
