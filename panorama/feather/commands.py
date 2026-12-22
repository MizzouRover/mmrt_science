"""
Routes command lines from the data port to the right part: the pan axis, the
probe rig, or the soil probe. Hardware-free, so the laptop tests run this file too.

One line in, one line out:

    PROBE ...     see probe.py
    SOIL          -> OK SOIL 21.50 12.30 1234     deg C, % water by volume, raw count
                     or ERR SOIL NO_REPLY
    anything else goes to pan.py (PING, HOME, GOTO, POS?, OFF)

A probe move takes up to a minute, so the port is still read while it runs:
PROBE STOP stops the move, anything else gets ERR ... BUSY. If the computer on
the other end goes away, the probe stops too.
"""

import pan
import probe


class Commander:
    """
    reader:    a pan.LineReader on the data port
    write:     a function that sends one text line back
    connected: a function, True while a computer has the port open
    read_soil: a function returning the soil dict, or None if the probe is silent
    """

    def __init__(self, reader, write, connected, read_soil):
        self.reader = reader
        self.write = write
        self.connected = connected
        self.read_soil = read_soil
        self.pan_axis = None               # set after the axes are built, because
        self.probe_axis = None             # the probe axis needs should_stop first
        self.stop_line_seen = False

    def should_stop(self):
        """The probe axis calls this many times during a move."""
        if not self.connected():
            return True
        line = self.reader.poll()
        if line is None or not line.strip():
            return False
        words = line.upper().split()
        if words == ["PROBE", "STOP"]:
            self.stop_line_seen = True
            return True
        name = " ".join(words[:2]) if words[0] == "PROBE" else words[0]
        self.write("ERR " + name + " BUSY")
        return False

    def handle(self, line):
        words = line.upper().split()
        if not words:
            return None
        if words[0] == "PROBE":
            return probe.handle_words(self.probe_axis, words[1:])
        if words[0] == "SOIL":
            soil = self.read_soil()
            if soil is None:
                return "ERR SOIL NO_REPLY"
            return "OK SOIL %.2f %.2f %d" % (soil["soilC"], soil["vwc"], soil["raw"])
        return pan.handle_line(self.pan_axis, line)

    def poll(self):
        """Call this often. Handles one waiting command, if there is one."""
        line = self.reader.poll()
        if line is None:
            return
        self.stop_line_seen = False
        reply = self.handle(line)
        if reply:
            self.write(reply)
        if self.stop_line_seen:            # the STOP that cut that move short
            self.write("OK PROBE STOP %.2f" % self.probe_axis.mm())
