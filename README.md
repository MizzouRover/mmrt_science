# mmrt_science

Platform-level code for the science module on MMRTs 2026 mars rover.
Nothing here is ROS. It runs on a laptop, or on the Feather board in the weather module.

| Folder | What it is | Status |
| --- | --- | --- |
| `weather_bench/` | Weather module bench rig: air temp, humidity, pressure, UV and soil moisture. Fake sensors today, real sensors behind the same interface. Includes live charts, a browser lab page and the RS-485 soil probe reader. | Air, UV and STEMMA soil sensors tested on hardware in Nov 2026. RS-485 probe not yet tested on hardware. |
| `panorama/` | Stitches overlapping camera photos into one wide panorama with OpenCV. | Tested on the Nov 6 Navcam set and the Utah test frames. |
| `panorama/capture.py` | Headless pano capture for the B0280 on the pan stepper: focus sweep, exposure and white balance lock, home off the hall sensor, 10 frames with the angle logged per shot, then stitch. `--mock` runs it with no hardware. | Runs on mocks only. Not yet tested on the camera, stepper or Feather. |
| `panorama/feather/` | The Feather RP2040 main program (CircuitPython): weather and soil CSV on one USB serial port, commands for the pan motor and the soil probe rig on the other. | Logic tested on a laptop with fake boards. Not yet run on the board. |
| `panorama/soil_probe.py` | One soil reading: home the rig, push the probe in, average the RS-485 readings, pull it out, save a row. `--mock` runs it with no hardware. | Runs on mocks only. Not yet tested on the rig. |
| `tests/` | Checks that need no hardware. | `python3 -m unittest discover -s tests -v` |

## Quick start

Weather bench, no hardware needed:

    cd weather_bench
    pip install -r requirements.txt
    python3 bench.py --seconds 5      # raw CSV in the terminal
    python3 plot.py --fake            # live strip charts

Panorama (put photos in `panorama/captures/`, or pass `--input some_folder`):

    cd panorama
    uv venv .venv && uv pip install -r requirements.txt
    python panorama.py --show

Pano capture, no hardware needed (fake camera and fake Feather):

    cd panorama
    python capture.py check --mock    # pan motor only: home 3 times, timed moves
    python capture.py focus --mock    # focus sweep: keeps the sharpest frame
    python capture.py pano --mock     # home, lock exposure, 10 frames, stitch

On the rover, drop `--mock` and add `--heading <deg>` (compass heading the
camera faces at pan 0). Each run lands in `captures/<date_time>/` with the
frames, `manifest.csv` (pan angle and settings per frame) and `panorama.jpg`.
Soil probe rig, no hardware needed:

    cd panorama
    python soil_probe.py --mock                 # home, push, read, pull out
    python soil_probe.py --depth 80 --site A    # on the rover
    python soil_probe.py --home                 # raise it before driving

All five files in `panorama/feather/` go on CIRCUITPY, plus `sensors.py` and `soil485.py`
from `weather_bench/`. Replug the board after copying `boot.py`.

Each folder has more detail in its own README or file header.
Photos, virtual environments and recorded bench runs are git-ignored on purpose.
