"""
The weather box Feather's main program: weather CSV, camera pan, soil probe rig.

One sensor CSV line per sample goes out on the console port. In between
samples it listens on the data port for commands (see commands.py).

Copy onto CIRCUITPY: this file, boot.py, commands.py, pan.py and probe.py from
here, plus sensors.py and soil485.py from the weather bench folder. Then unplug
and replug the board, because boot.py only runs on a fresh power-up.

Nothing that is unplugged stops the rest. No mast sensors: the pan and probe
still work. No soil probe: its two columns stay empty.

The CSV pauses while a motor moves (up to about a minute for the probe). The
timestamps in each row show the gap.
"""

import time

import board
import busio
import usb_cdc

import pan
import probe
from commands import Commander
from sensors import HEADER, csv_line, RealSensors
from soil485 import PatientProbe, SoilProbe

HZ = 2.0
RETRY_S = 5.0          # how long to leave missing mast sensors alone before trying again

# rs485_invert=True makes D5 go HIGH while sending, which is what the SP3485 wants.
uart = busio.UART(board.TX, board.RX, baudrate=9600, timeout=0.02,
                  rs485_dir=board.D5, rs485_invert=True)
soil = PatientProbe(SoilProbe(uart))

port = usb_cdc.data    # None if boot.py isn't on the board (or it wasn't replugged)
commander = None
pan_axis = pan.make_board_axis()   # made even with no data port, so both drivers get
                                   # switched off instead of holding the motors hot
if port:
    # If the computer has gone away, a reply has no reader. Give up on it after
    # 0.1 s instead of stalling the loop.
    port.write_timeout = 0.1

    def reply(text):
        if port.connected:
            port.write((text + "\n").encode())

    commander = Commander(pan.LineReader(port), reply, lambda: port.connected, soil.read_now)
    commander.pan_axis = pan_axis
    commander.probe_axis = probe.make_board_axis(commander.should_stop)
else:
    probe.make_board_axis(lambda: False)

print(HEADER)
if commander is None:
    print("# motors disabled: no data port. Copy boot.py and replug the Feather.")

sensors = None
next_try = 0.0
next_sample = time.monotonic()
while True:
    if commander:
        try:
            commander.poll()
        except (OSError, RuntimeError, ValueError) as e:
            print("# command failed:", e)      # the computer sees no reply and times out

    now = time.monotonic()
    if now < next_sample:
        continue
    next_sample = now + 1.0 / HZ

    try:
        if sensors is None and now >= next_try:
            next_try = now + RETRY_S
            sensors = RealSensors(soil_probe=soil)
        if sensors:
            print(csv_line(sensors.read()))
    except (OSError, RuntimeError, ValueError) as e:
        # A pulled cable lands here. Start the sensors over when they come back.
        print("# mast sensors not answering:", e)
        sensors = None
        next_try = now + RETRY_S
