"""
Soil probe insertion rig: one stepper on a lead screw pushes the RS485 soil
probe into the ground and pulls it back out. Runs on the weather box Feather
(CircuitPython) and, unchanged, on a laptop inside the mock Feather.

Hardware: TMC2209 driver in STEP/DIR mode -> NEMA17 -> T8x2 lead screw (2 mm per
turn) -> carriage. A limit switch at the top of travel marks zero.
Position is in mm and grows DOWNWARD: 0 is where the switch trips, 85 is fully in.

Two things worth knowing about this axis:
- The screw is self-locking: the soil can't push the carriage back up. So the
  driver is switched off after every move and the probe still stays put.
- The motor has no way to feel a rock. If it hits one it skips steps and keeps
  counting. But then the carriage reaches the switch EARLY on the way back up,
  and the size of that error is exactly how far short the probe stopped. HOME
  reports it as "slip", so every push gets a truth check.

Commands (see commands.py for how they arrive):

    PROBE HOME     -> OK PROBE HOME slip 0.02     raise until the switch trips
                      or ERR PROBE HOME NO_SWITCH / STUCK_ON_SWITCH / STOPPED 12.30
    PROBE DOWN 80  -> OK PROBE DOWN 80.00         go to 80 mm below the switch
                      or ERR PROBE DOWN NOT_HOMED / RANGE 2-85 / BAD_NUMBER /
                      SWITCH_EARLY / STOPPED 12.30
    PROBE POS?     -> OK PROBE POS? 80.00 HOMED   (or NOT_HOMED)
    PROBE STOP     -> OK PROBE STOP 41.20         works in the middle of a move
    PROBE OFF      -> OK PROBE OFF                driver off, HOME needed next
"""

from pan import busy_wait_us

# 200 full steps x 8 microsteps per turn, 2 mm per turn.
STEPS_PER_MM = 200 * 8 / 2.0          # 800

# The rig has 91 mm of travel below the switch (21 Probe Insertion Rig, rig.py).
# 85 is what the probe needs. The 6 mm left over is more than BACK_OFF_MAX_MM on
# purpose: homing with a jammed switch can't run off the bottom.
MIN_MM = 2.0                          # parked: just clear of the switch
MAX_MM = 85.0

# Wait between STEP pulses, in microseconds. Slow on purpose: a stepper pushes
# hardest at low speed, and pushing is the whole job.
START_DELAY_US = 1500                 # 0.8 mm/s, start and end of a move
CRUISE_DELAY_US = 600                 # 2.1 mm/s, about 41 s for the full stroke
HOME_DELAY_US = 2500                  # 0.5 mm/s, the final careful approach
RAMP_STEPS = 200                      # speed up and slow down over 0.25 mm

SEARCH_MM = 95.0                      # no switch after this much travel: give up
SEARCH_EXTRA_MM = 5.0                 # if we know where we are, only look this much further
BACK_OFF_MM = 2.0                     # drop this far off the switch, then creep back
BACK_OFF_MAX_MM = 4.0                 # still pressed after this: jammed or unplugged
STOP_CHECK_STEPS = 80                 # look for STOP every 0.1 mm

# Flip this if DOWN moves the carriage up on the real rig (or swap one coil pair).
DOWN_DIR_LEVEL = True


class ProbeAxis:
    """
    step_pin, dir_pin, enable_pin: objects with a writable .value (True/False).
    switch_pressed: a function, True while the top limit switch is pressed.
    should_stop: a function checked during moves, True means stop now.
    """

    def __init__(self, step_pin, dir_pin, enable_pin, switch_pressed,
                 should_stop=lambda: False, wait_us=busy_wait_us):
        self.step_pin = step_pin
        self.dir_pin = dir_pin
        self.enable_pin = enable_pin
        self.switch_pressed = switch_pressed
        self.should_stop = should_stop
        self.wait_us = wait_us
        self.position = 0             # in microsteps below the switch
        self.homed = False            # may we trust position enough to move to a depth?
        self.counting = False         # do we have an old zero to compare a new one with?
        self.slip_mm = 0.0
        self.disable()

    def enable(self):
        self.enable_pin.value = False      # TMC2209 EN is active LOW: low = motor on

    def disable(self):
        self.enable_pin.value = True

    def mm(self):
        return self.position / STEPS_PER_MM

    def _travel(self, mm, down, cruise_us, until=None):
        """
        Move up to `mm`. Returns "DONE", "HIT" (until() came true) or "STOPPED".
        STOP slows down over the ramp. A hit stops dead, because at the top there
        is only 1.5 mm between the switch and the hard stop.
        """
        count = int(round(mm * STEPS_PER_MM))
        change = 1 if down else -1
        self.dir_pin.value = DOWN_DIR_LEVEL if down else not DOWN_DIR_LEVEL
        start_us = max(START_DELAY_US, cruise_us)
        stopped = False
        i = 0
        while i < count:
            if until and until():
                # Even if a STOP is already slowing it down: "HIT" would let
                # home() carry on with its next move and the STOP would be lost.
                return "STOPPED" if stopped else "HIT"
            if not stopped and i % STOP_CHECK_STEPS == 0 and self.should_stop():
                stopped = True
                count = min(count, i + min(i, RAMP_STEPS))      # slow down, then stop
                continue
            from_end = min(i, count - 1 - i, RAMP_STEPS)
            delay = start_us - (start_us - cruise_us) * from_end / RAMP_STEPS
            self.step_pin.value = True
            self.wait_us(2)
            self.step_pin.value = False
            self.wait_us(delay)
            self.position += change
            i += 1
        if stopped:
            return "STOPPED"
        return "HIT" if until and until() else "DONE"

    def _leave_switch(self):
        """Drop until the switch lets go, then BACK_OFF_MM more. Error word or None."""
        result = self._travel(BACK_OFF_MAX_MM, True, HOME_DELAY_US,
                              until=lambda: not self.switch_pressed())
        if result == "DONE":
            # Motor not turning, or switch jammed. Go back to where we started, or
            # every retry would creep further down and run off the bottom.
            self._travel(BACK_OFF_MAX_MM, False, HOME_DELAY_US)
            return "STUCK_ON_SWITCH"
        if result == "HIT":
            result = self._travel(BACK_OFF_MM, True, CRUISE_DELAY_US)
        return "STOPPED" if result == "STOPPED" else None

    def home(self):
        """Raise to the switch and set zero there. Returns an error word or None."""
        self.enable()
        try:
            return self._home()
        finally:
            self.disable()

    def _home(self):
        if not self.switch_pressed():
            # An unplugged switch looks like one that isn't pressed, so the carriage
            # would push against the top stop until this distance runs out.
            far = SEARCH_MM
            if self.counting:
                far = min(far, self.mm() + SEARCH_EXTRA_MM)
            result = self._travel(far, False, CRUISE_DELAY_US, until=self.switch_pressed)
            if result == "STOPPED":
                return "STOPPED"           # still knows where it is if it did before
            if result == "DONE":
                self.homed = self.counting = False     # so the next HOME looks all the way
                return "NO_SWITCH"
        # Found it fast. Now drop off it and come back slowly for a repeatable zero.
        # From here an interrupted move leaves zero in doubt, so ask for a new HOME.
        self.homed = False
        error = self._leave_switch()
        if error:
            return error
        result = self._travel(BACK_OFF_MAX_MM + BACK_OFF_MM, False, HOME_DELAY_US,
                              until=self.switch_pressed)
        if result != "HIT":
            return "STOPPED" if result == "STOPPED" else "NO_SWITCH"
        self.slip_mm = self.mm() if self.counting else 0.0
        self.position = 0
        self.counting = True
        result = self._travel(MIN_MM, True, CRUISE_DELAY_US)
        if result == "STOPPED":
            return "STOPPED"
        self.homed = True
        return None

    def down_to(self, mm):
        """Move to `mm` below the switch. Returns an error word or None."""
        delta = mm - self.mm()
        self.enable()
        try:
            if delta >= 0:
                result = self._travel(delta, True, CRUISE_DELAY_US)
            else:
                result = self._travel(-delta, False, CRUISE_DELAY_US, until=self.switch_pressed)
        finally:
            self.disable()
        if result == "HIT":                # reached the top too soon: steps were lost on
            self.homed = False             # the way down. The next HOME says how many.
            return "SWITCH_EARLY"
        return "STOPPED" if result == "STOPPED" else None


def handle_words(axis, words):
    """Do one PROBE command. words is everything after PROBE, in capitals."""
    cmd = words[0] if words else "?"
    ok, err = "OK PROBE " + cmd, "ERR PROBE " + cmd

    def failed(error):
        return err + " " + error + (" %.2f" % axis.mm() if error == "STOPPED" else "")

    if cmd == "HOME":
        error = axis.home()
        return failed(error) if error else ok + " slip %.2f" % axis.slip_mm

    if cmd == "DOWN":
        if not axis.homed:
            return err + " NOT_HOMED"
        try:
            mm = float(words[1])
        except (IndexError, ValueError):
            return err + " BAD_NUMBER"
        if not MIN_MM <= mm <= MAX_MM:     # also refuses "nan"
            return err + " RANGE %.0f-%.0f" % (MIN_MM, MAX_MM)
        error = axis.down_to(mm)
        return failed(error) if error else ok + " %.2f" % axis.mm()

    if cmd == "POS?":
        return ok + " %.2f %s" % (axis.mm(), "HOMED" if axis.homed else "NOT_HOMED")

    if cmd == "STOP":                      # nothing is moving if we got here
        return ok + " %.2f" % axis.mm()

    if cmd == "OFF":
        axis.disable()
        axis.homed = axis.counting = False
        return ok

    return err + " UNKNOWN"


def make_board_axis(should_stop):
    """Build a ProbeAxis on the real Feather pins (drawing WX-402)."""
    import board
    import digitalio

    def output(pin):
        io = digitalio.DigitalInOut(pin)
        io.direction = digitalio.Direction.OUTPUT
        return io

    # Adafruit 818 has two terminals that connect when it is pressed: one to A2,
    # one to GND. So LOW = pressed. Check it by hand before the first HOME.
    switch = digitalio.DigitalInOut(board.A2)
    switch.direction = digitalio.Direction.INPUT
    switch.pull = digitalio.Pull.UP

    enable = output(board.A1)
    enable.value = True                    # motor off before anything else
    return ProbeAxis(output(board.D12), output(board.A0), enable,
                     switch_pressed=lambda: not switch.value, should_stop=should_stop)
