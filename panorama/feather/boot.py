"""
Runs once when the Feather powers up, before code.py. It turns on a second USB
serial port (the "data" port) so pan commands get their own channel and the
weather CSV on the console port stays clean.

After copying this onto CIRCUITPY, unplug and replug the Feather: boot.py only
takes effect on a fresh power-up, not on a soft reload.
"""

import usb_cdc

usb_cdc.enable(console=True, data=True)
