"""
Headless panorama capture for the B0280 pano camera on the pan stepper.

Three jobs:

  python capture.py check             pan motor only, no camera: ping, home a
                                      few times, timed moves, park
  python capture.py focus             focus sweep: turn the lens ring while it
                                      watches; it keeps the sharpest frame
  python capture.py pano              home, meter, lock, pan through 10 frames,
                                      stitch with panorama.py

Add --mock to any of them to run on a laptop with no hardware: a fake camera
and a fake Feather (running the real feather/pan.py logic) stand in.

Program layout for `pano` (start reading at run_pano()):
1. Connect to the camera and the Feather, check the Feather answers PING.
2. HOME: the Feather finds the hall-sensor magnet and calls that 0 deg.
3. Meter: visit a few angles with auto exposure on, note what auto picks,
   then lock exposure + white balance to the median so every frame matches.
4. Pan: for each angle, GOTO, wait for the shake to die, throw away stale
   frames, save one, log a row in manifest.csv.
5. Park: back to 0 the way it came (no cable wrap), motor off.
6. Stitch: run panorama.py on the new folder.

Each run gets its own folder, captures/YYYY-MM-DD_HHMMSS/, holding frames/,
panorama.jpg, manifest.csv (one row per frame) and run.json (settings for the
whole run). The focus sweep saves its sharpest frame in captures/focus/.
"""

import argparse
import csv
import json
import statistics
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2

from capture_camera import CameraError, MockCamera, SweepingRing, UvcCamera
from capture_link import FeatherLink, LinkError, MockFeather, pan

MAX_PAN_DEG = pan.MAX_DEG   # the Feather refuses angles past this (no slip ring)

HERE = Path(__file__).resolve().parent
CAPTURE_ROOT = HERE / "captures"

FRAMES = 10                 # 360 / 10 = 36 deg apart; with a ~55 deg lens that's ~35% overlap
HFOV_DEG = 55.0             # B0280 with the 6 mm lens, horizontal (datasheet's 65 is diagonal)
SETTLE_S = 0.5              # wait after each move for the mast to stop shaking
METER_ANGLES = [0, 90, 180, 270]   # where auto exposure gets sampled before locking
TUNE_PASSES = 3             # brightness-matching passes when the camera hides its auto exposure
TUNE_TOLERANCE = 0.05       # stop tuning once brightness is within 5% of what auto aimed for
JPEG_QUALITY = 95           # saved frames
FOCUS_JPEG_QUALITY = 90     # focus metric: any fixed value works, it just has to stay fixed
FOCUS_CROP = 1 / 3          # focus judged on the middle third of the frame
# Which way the camera turns for a positive pan angle, seen from above. Only
# matters for the heading column. Check it on the first real run: if headings
# come out mirrored, flip this.
PAN_CLOCKWISE = True


# ---------------------------------------------------------------------------
# Setup
# ---------------------------------------------------------------------------

def open_hardware(args, want_link=True, ring=None):
    """Returns (camera, link). In mock mode both are fakes that share one shaft."""
    if args.mock:
        link = MockFeather(seed=args.seed)
        camera = MockCamera(angle_source=link.true_angle, ring_source=ring)
        return camera, link
    # Link first: if the camera then fails, close the link so the port is free.
    link = FeatherLink(args.port) if want_link else None
    try:
        camera = UvcCamera(args.camera)
    except CameraError:
        if link:
            link.close()
        raise
    return camera, link


def make_run_folder():
    # Frames get their own subfolder: panorama.py stitches every image in a
    # folder, so the finished panorama.jpg must not sit next to them.
    stamp = datetime.now().strftime("%Y-%m-%d_%H%M%S")
    folder, n = CAPTURE_ROOT / stamp, 2
    while folder.exists():                    # two runs in the same second: add _2, _3, ...
        folder, n = CAPTURE_ROOT / f"{stamp}_{n}", n + 1
    (folder / "frames").mkdir(parents=True)
    return folder


# ---------------------------------------------------------------------------
# Exposure and white balance lock
# ---------------------------------------------------------------------------

def meter_and_lock(camera, link, manual):
    """
    Pick one exposure, gain and white balance for the whole pano and lock them.

    Locking at a single angle is risky: if the sun is in that frame, auto
    exposure darkens everything. So sample a few angles and take the median.
    `manual` holds any values given on the command line; those win.
    Returns the settings actually in force (as the camera reports them), or None.
    """
    camera.unlock()
    samples, auto_brightness = [], []
    for angle in METER_ANGLES:
        link.send(f"GOTO {angle}")
        camera.settle_auto()
        reading = camera.read_settings()
        if reading is None:
            break
        samples.append(reading)
        auto_brightness.append(mean_brightness(camera.fresh_frame()))
        print(f"  meter at {angle:3d} deg: exposure {reading['exposure']}, "
              f"gain {reading['gain']}, wb {reading['wb']}, brightness {auto_brightness[-1]:.0f}")

    if not samples:
        print("  can't read camera settings here; leaving auto on")
        given = [f"--{k}" for k in ("exposure", "gain", "wb") if manual.get(k) is not None]
        if given:
            print(f"  {', '.join(given)} ignored: locking the camera needs Linux with v4l2-ctl")
        return None

    chosen = {}
    for key in ("exposure", "gain", "wb"):
        values = [s[key] for s in samples if s[key] is not None]
        chosen[key] = int(round(statistics.median(values))) if values else None
        if manual.get(key) is not None:
            chosen[key] = manual[key]
    for key, what in (("exposure", "exposure"), ("wb", "white balance")):
        if chosen[key] is None:
            print(f"  warning: no {what} value to lock to, so {what} stays on auto")

    # Many USB cameras keep reporting their stored manual exposure while auto is
    # on, so every angle reads the same number. Locking to that would use a stale
    # default. Instead, start from it and adjust until locked frames are as bright
    # as auto made them.
    exposures = {s["exposure"] for s in samples}
    stale = (len(samples) > 1 and len(exposures) == 1
             and manual.get("exposure") is None and chosen["exposure"] is not None)
    if stale:
        print("  exposure read the same at every angle: the camera isn't reporting its auto "
              "value. Tuning by frame brightness instead.")
        target = statistics.median(auto_brightness)

        def measure():
            readings = []
            for angle in METER_ANGLES:
                link.send(f"GOTO {angle}")
                readings.append(mean_brightness(camera.fresh_frame()))
            return statistics.median(readings)

        chosen, got = tune_exposure(camera, chosen, target, measure)
        print(f"  tuned: exposure {chosen['exposure']}, brightness {got:.0f} (auto aimed for {target:.0f})")

    actual = camera.lock(chosen)
    print(f"  locked: exposure {actual['exposure']}, gain {actual['gain']}, wb {actual['wb']}")
    # Cameras round to their own step size (white balance often in 100 K steps),
    # so only a difference bigger than ~2% means the lock didn't take.
    def off(key):
        want, got = chosen[key], actual.get(key)
        return want is not None and (got is None or abs(got - want) > max(1, 0.02 * abs(want)))
    if any(off(k) for k in chosen):
        print(f"  WARNING: asked for {chosen}, camera reports {actual}. Lock didn't fully stick.")
    return actual


def mean_brightness(frame):
    """Average pixel value, 0 (black) to 255 (white)."""
    return float(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).mean())


def tune_exposure(camera, settings, target, measure):
    """
    Adjust the locked exposure until measure() (mean brightness with the lock on)
    comes within TUNE_TOLERANCE of target. Brightness scales roughly in
    proportion to exposure, so each pass scales by target / measured; a clipped
    sky breaks that a little, which is why it gets a few passes.
    Returns (settings, last measured brightness).
    """
    got = 0.0
    for _ in range(TUNE_PASSES):
        camera.lock(settings)
        got = measure()
        if got < 1 or abs(got - target) <= TUNE_TOLERANCE * target:
            break
        new = max(1, int(round(settings["exposure"] * target / got)))
        if new == settings["exposure"]:
            break
        settings = dict(settings, exposure=new)
    return settings, got


# ---------------------------------------------------------------------------
# The pano run
# ---------------------------------------------------------------------------

def heading_for(pan_deg, heading_at_zero):
    if heading_at_zero is None:
        return ""
    sign = 1 if PAN_CLOCKWISE else -1
    return f"{(heading_at_zero + sign * pan_deg) % 360:.1f}"


def take_frame(camera, link, angle, folder, index, heading_at_zero, settings):
    """Move, settle, capture, save. Returns the manifest row. One retry on failure."""
    for attempt in (1, 2):
        try:
            reply = link.send(f"GOTO {angle:.2f}")          # "POS 36.00"
            try:
                pan_deg = float(reply.split()[1])
            except (IndexError, ValueError):
                raise LinkError(f"garbled reply to GOTO: {reply!r}")
            time.sleep(SETTLE_S)
            frame = camera.fresh_frame()
            name = f"frame_{index:02d}.jpg"
            if not cv2.imwrite(str(folder / "frames" / name), frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY]):
                raise CameraError(f"could not save {name}")
            break
        except (LinkError, CameraError) as err:
            if attempt == 2:
                raise
            print(f"  frame {index} failed ({err}); trying once more")

    # Mean brightness per frame: if the exposure lock held, these stay close.
    brightness = mean_brightness(frame)
    print(f"  frame {index:2d}  pan {pan_deg:6.2f} deg  brightness {brightness:5.1f}")
    s = settings or {}
    return {
        "frame": index, "file": name, "pan_deg": f"{pan_deg:.2f}",
        "heading_deg": heading_for(pan_deg, heading_at_zero),
        "time": datetime.now().isoformat(timespec="milliseconds"),
        "exposure": s.get("exposure", ""), "gain": s.get("gain", ""), "wb": s.get("wb", ""),
        "brightness": f"{brightness:.1f}",
    }


def run_pano(args):
    camera, link = open_hardware(args)
    folder = make_run_folder()
    rows, settings = [], None
    started = datetime.now().isoformat(timespec="seconds")
    try:
        print("Checking the Feather...")
        version = link.send("PING")
        print(f"  {version} on {link.port_name}")

        print("Homing...")
        link.send("HOME")
        print("  at zero")

        print("Metering exposure...")
        manual = {"exposure": args.exposure, "gain": args.gain, "wb": args.wb}
        settings = meter_and_lock(camera, link, manual)

        print(f"Taking {args.frames} frames...")
        # 36 deg apart for 10 frames. With more than 36 frames, 360/N spacing would
        # push the last stop past the Feather's travel limit, so squeeze to fit.
        step = min(360.0 / args.frames, MAX_PAN_DEG / (args.frames - 1))
        for i in range(args.frames):
            rows.append(take_frame(camera, link, i * step, folder, i, args.heading, settings))
    finally:
        # Whatever happened, park the camera and cut motor current. Each step gets
        # its own try, so a failed park still turns the motor off.
        try:
            link.send("GOTO 0")
        except LinkError as err:
            print(f"  couldn't park the pan motor: {err}")
        try:
            link.send("OFF")
        except LinkError as err:
            print(f"  couldn't switch the pan motor off: {err}  (unplug the motor supply)")
        try:
            camera.unlock()
        except CameraError as err:
            print(f"  couldn't switch the camera back to auto: {err}")
        camera.close()
        link.close()
        write_records(folder, rows, settings, args, started)

    print(f"Saved {len(rows)} frames to {folder}")
    if args.no_stitch:
        return 0
    return stitch(folder)


def write_records(folder, rows, settings, args, started):
    if rows:
        with open(folder / "manifest.csv", "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    info = {
        "started": started, "mock": args.mock, "frames_planned": args.frames,
        "frames_saved": len(rows), "hfov_deg": HFOV_DEG,
        "heading_at_pan_zero_deg": args.heading, "pan_clockwise": PAN_CLOCKWISE,
        "locked_settings": settings,
    }
    (folder / "run.json").write_text(json.dumps(info, indent=2) + "\n")


def stitch(folder):
    """Hand the folder to panorama.py. Its exit code says whether it worked."""
    print("Stitching...")
    cmd = [sys.executable, str(HERE / "panorama.py"), "--input", str(folder / "frames"),
           "--output", str(folder / "panorama.jpg"), "--in-order", "--hfov", str(HFOV_DEG)]
    result = subprocess.run(cmd)
    if result.returncode == 0:
        print(f"Panorama: {folder / 'panorama.jpg'}")
    else:
        print("Stitch failed; the frames are still saved. See panorama.py's message above.")
    return result.returncode


# ---------------------------------------------------------------------------
# Pan motor check (no camera)
# ---------------------------------------------------------------------------

CHECK_MOVES = [36, 72, 180, 324, 0]     # one frame step, then longer moves, then home


def planned_move_s(degrees):
    """How long a move of this size should take if the Feather hit its step
    timing exactly, using the same speed ramp as pan.py. CircuitPython adds its
    own time per step on top, so real moves come out somewhat slower."""
    count = int(round(abs(degrees) * pan.STEPS_PER_DEG))
    total_us = 0.0
    for i in range(count):
        from_end = min(i, count - 1 - i)
        if from_end >= pan.RAMP_STEPS:
            total_us += pan.CRUISE_DELAY_US
        else:
            fraction = from_end / pan.RAMP_STEPS
            total_us += pan.START_DELAY_US - (pan.START_DELAY_US - pan.CRUISE_DELAY_US) * fraction
    return total_us / 1e6


def timed(link, command):
    start = time.monotonic()
    reply = link.send(command)
    return reply, time.monotonic() - start


def run_check(args):
    """
    Bench check for the pan motor, run before the camera is involved.
    Answers: does the Feather answer, does homing land in the same place every
    time, and how fast do moves really run on the RP2040.
    """
    # The mock keeps real time here, so the timing column means something.
    link = MockFeather(seed=args.seed, realtime=True) if args.mock else FeatherLink(args.port)
    try:
        version = link.send("PING")
        print(f"Feather answers: {version} on {link.port_name}")

        print(f"\nHoming {args.homes} times. Put a pencil mark where the camera points after")
        print("the first one; every later home should stop on that same mark.")
        for n in range(1, args.homes + 1):
            if n > 1:
                link.send("GOTO 180")             # go away so homing has to come back
            _, took = timed(link, "HOME")
            print(f"  home {n}: {took:5.2f} s")

        print("\nTimed moves (slower than planned is expected; skipped steps are not):")
        here = 0.0
        for target in CHECK_MOVES:
            reply, took = timed(link, f"GOTO {target}")
            plan = planned_move_s(target - here)
            ratio = f"{took / plan:4.1f}x planned" if plan > 0.05 else ""
            print(f"  {here:5.0f} -> {target:3d} deg  {took:5.2f} s   planned {plan:5.2f} s  {ratio}")
            here = target

        reply, _ = timed(link, "POS?")
        print(f"\nFeather reports: {reply}")
        print("If the camera isn't back on the pencil mark, the motor skipped steps:")
        print("raise CRUISE_DELAY_US in feather/pan.py, or check the driver current.")
    finally:
        try:
            link.send("OFF")
        except LinkError as err:
            print(f"  couldn't switch the pan motor off: {err}  (unplug the motor supply)")
        link.close()
    return 0


# ---------------------------------------------------------------------------
# Focus sweep
# ---------------------------------------------------------------------------

def sharpness_kb(frame):
    """Size of the frame's middle as a JPEG, in KB. Sharp detail compresses badly,
    so at fixed exposure and quality, bigger file = sharper image."""
    h, w = frame.shape[:2]
    ch, cw = int(h * FOCUS_CROP), int(w * FOCUS_CROP)
    y0, x0 = (h - ch) // 2, (w - cw) // 2
    crop = frame[y0:y0 + ch, x0:x0 + cw]
    if crop.size == 0:
        return None                             # empty or tiny frame: skip it
    try:
        ok, buf = cv2.imencode(".jpg", crop, [cv2.IMWRITE_JPEG_QUALITY, FOCUS_JPEG_QUALITY])
    except cv2.error:
        ok = False
    return len(buf) / 1024 if ok else None      # None = bad frame, skip it


def run_focus(args):
    ring = SweepingRing() if args.mock else None
    camera, _ = open_hardware(args, want_link=False, ring=ring)
    print("Aim at something far away with lots of detail (not sky).")

    # Lock exposure first: a brightness change also changes file size and would
    # look like a focus change.
    # The camera's reported exposure may be stale (see meter_and_lock), so check
    # the locked frame against auto's brightness and adjust.
    camera.settle_auto()
    settings = camera.read_settings()
    if settings and settings.get("exposure") is not None:
        target = mean_brightness(camera.fresh_frame())
        settings, got = tune_exposure(camera, settings, target,
                                      lambda: mean_brightness(camera.fresh_frame()))
        camera.lock(settings)
        print(f"Exposure locked for the sweep: {settings} "
              f"(brightness {got:.0f}, auto gave {target:.0f})")

    stop = threading.Event()
    if args.seconds is None:
        print("Turn the focus ring slowly through sharp and back. Press Enter when done.")
        threading.Thread(target=lambda: (input(), stop.set()), daemon=True).start()
    else:
        print(f"Sweeping for {args.seconds:.0f} s.")
        timer = threading.Timer(args.seconds, stop.set)
        timer.daemon = True                  # so Ctrl-C exits at once instead of waiting it out
        timer.start()

    best_kb, best_frame = 0.0, None
    try:
        while not stop.is_set():
            frame = camera.live_frame()
            kb = sharpness_kb(frame)
            if kb is None:
                continue
            if kb > best_kb:
                best_kb, best_frame = kb, frame
            bar = "#" * int(10 * kb / best_kb) if best_kb else ""
            print(f"\r  now {kb:6.1f} KB   best {best_kb:6.1f} KB   [{bar:<10}]", end="", flush=True)
    finally:
        print()
        camera.unlock()
        camera.close()

    if best_frame is None:
        print("No frames came in.")
        return 1
    # Its own folder, so a plain `python panorama.py` on captures/ never picks it up.
    out_dir = CAPTURE_ROOT / "focus"
    out_dir.mkdir(parents=True, exist_ok=True)
    out = out_dir / datetime.now().strftime("best_%Y-%m-%d_%H%M%S.jpg")
    cv2.imwrite(str(out), best_frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
    print(f"Sharpest: {best_kb:.1f} KB. Saved as {out}")
    print("Turn the ring back until 'now' reads close to that, then lock the thumbscrew.")
    return 0


# ---------------------------------------------------------------------------

def parse_args():
    p = argparse.ArgumentParser(description="Capture a panorama with the B0280 on the pan stepper.")
    p.add_argument("mode", choices=["pano", "focus", "check"])
    p.add_argument("--mock", action="store_true", help="fake camera and Feather, no hardware needed")
    p.add_argument("--camera", type=int, default=0, help="camera index (0 = first camera)")
    p.add_argument("--port", help="Feather data serial port (found automatically if left out)")
    p.add_argument("--frames", type=int, default=FRAMES, choices=range(2, 101), metavar="2-100",
                   help="frames per pano (default 10)")
    p.add_argument("--heading", type=float, default=None,
                   help="compass heading the camera faces at pan 0, from the rover's IMU/GPS")
    p.add_argument("--exposure", type=int, help="force this exposure instead of metering")
    p.add_argument("--gain", type=int, help="force this gain")
    p.add_argument("--wb", type=int, help="force this white balance (kelvin)")
    p.add_argument("--no-stitch", action="store_true", help="capture only, skip panorama.py")
    p.add_argument("--seconds", type=float, help="focus mode: stop after this long instead of on Enter")
    p.add_argument("--homes", type=int, default=3, choices=range(1, 21), metavar="1-20",
                   help="check mode: how many times to home (default 3)")
    p.add_argument("--seed", type=int, help="mock only: fixes the fake shaft's starting angle")
    return p.parse_args()


def main():
    args = parse_args()
    # Print each line as it happens, even when piped to a log, so our lines and
    # panorama.py's lines come out in the right order.
    sys.stdout.reconfigure(line_buffering=True)
    if args.mock and args.mode == "focus" and args.seconds is None:
        args.seconds = 8.0            # the mock ring sweeps on its own; no need to wait on Enter
    try:
        modes = {"pano": run_pano, "focus": run_focus, "check": run_check}
        return modes[args.mode](args)
    except (LinkError, CameraError) as err:
        print(f"\nSTOPPED: {err}")
        return 1
    except KeyboardInterrupt:
        print("\nStopped by Ctrl-C.")
        return 1


if __name__ == "__main__":
    sys.exit(main())
