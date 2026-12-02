"""
The weather box Feather's main program, with pan control added.

It does the same job as the weather bench's code.py (one sensor CSV line
per sample on the console port) and, in between samples, listens on the data
port for pan commands from capture.py.

Copy onto CIRCUITPY: this file, boot.py, pan.py, and sensors.py (from the
weather bench folder). This replaces the bench code.py on the board.

While a pan move runs, the CSV pauses for that long (under half a second for a
36 deg step, up to ~6 s for homing). The timestamps in each CSV row show the gap.
"""

import time

import usb_cdc

from sensors import HEADER, csv_line, RealSensors
from pan import LineReader, handle_line, make_board_axis

HZ = 2.0

sensors = RealSensors()
axis = make_board_axis()

# usb_cdc.data is None if boot.py isn't on the board (or the board wasn't replugged).
reader = LineReader(usb_cdc.data) if usb_cdc.data else None
if usb_cdc.data:
    # If capture.py has gone away (Ctrl-C mid-move), a reply has no reader.
    # Give up on it after 0.1 s instead of stalling the weather loop.
    usb_cdc.data.write_timeout = 0.1

print(HEADER)
if reader is None:
    print("# pan disabled: no data port. Copy boot.py and replug the Feather.")

next_sample = time.monotonic()
while True:
    if reader:
        line = reader.poll()
        if line is not None:
            reply = handle_line(axis, line)
            if reply and usb_cdc.data.connected:     # nobody listening: drop the reply
                usb_cdc.data.write((reply + "\n").encode())

    now = time.monotonic()
    if now >= next_sample:
        print(csv_line(sensors.read()))
        next_sample = now + 1.0 / HZ
