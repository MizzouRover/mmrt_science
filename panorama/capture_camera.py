"""
The camera layer for capture.py. Two versions with the same methods:

- UvcCamera: the real B0280 (or any UVC webcam) through OpenCV. Exposure and
  white balance get read and locked with `v4l2-ctl` on Linux (the Jetson).
  On macOS there's no reliable way to lock them from a script, so it warns and
  carries on with auto.
- MockCamera: cuts the view for the current pan angle out of a wide test
  panorama, fakes auto exposure, and blurs the picture according to a simulated
  focus ring, so every step of capture.py runs on a laptop.

Settings travel as a plain dict: {"exposure": ..., "gain": ..., "wb": ...}.
Exposure is in the camera's own units (UVC: 100 microseconds per count).
"""

import math
import platform
import shutil
import subprocess
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent


class CameraError(RuntimeError):
    pass


class UvcCamera:
    WIDTH, HEIGHT = 4032, 3040        # B0280 full resolution, MJPG at ~10 fps over USB 2.0
    STALE_FRAMES = 5                  # frames to throw away after a move (driver keeps a queue)

    def __init__(self, index=0, width=WIDTH, height=HEIGHT):
        self.index = index
        backend = cv2.CAP_V4L2 if platform.system() == "Linux" else cv2.CAP_ANY
        self.cap = cv2.VideoCapture(index, backend)
        if not self.cap.isOpened():
            raise CameraError(f"No camera at index {index}. Try --camera 1, 2, ...")
        # MJPG first: at full size, uncompressed frames don't fit through USB 2.0.
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        got = (int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        print(f"Camera {index} open at {got[0]} x {got[1]}")
        if got != (width, height):
            print(f"  warning: asked for {width} x {height}; the camera picked {got[0]} x {got[1]}")
        try:
            self.v4l2 = _V4l2Controls(f"/dev/video{index}") if platform.system() == "Linux" else None
        except CameraError:
            self.cap.release()                # don't leave the camera busy for the next try
            raise
        if self.v4l2 is None:
            print("  warning: not on Linux, so exposure and white balance can't be locked. "
                  "Frames will use auto. Fine for a desk test, not for a real pano.")

    def live_frame(self):
        """The next frame off the stream, for the focus sweep. May be slightly old."""
        ok, frame = self.cap.read()
        if not ok:
            raise CameraError("Camera stopped sending frames")
        return frame

    def fresh_frame(self):
        """A frame taken after now: throw away whatever was queued during the move."""
        for _ in range(self.STALE_FRAMES):
            self.cap.grab()
        return self.live_frame()

    def settle_auto(self, seconds=1.5):
        """Let auto exposure catch up after pointing somewhere new."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.cap.grab()

    def read_settings(self):
        return self.v4l2.read() if self.v4l2 else None

    def lock(self, settings):
        """Switch auto off and hold these values. Returns what the camera reports back."""
        return self.v4l2.lock(settings) if self.v4l2 else None

    def unlock(self):
        if self.v4l2:
            self.v4l2.unlock()

    def close(self):
        self.cap.release()


class _V4l2Controls:
    """
    Reads and sets the camera's exposure, gain and white balance with v4l2-ctl.
    Linux kernels renamed these controls around 5.x, so look up which names this
    camera actually has instead of guessing.
    """

    NAMES = {
        "auto_exposure": ["auto_exposure", "exposure_auto"],          # 1 = manual, 3 = auto
        "exposure": ["exposure_time_absolute", "exposure_absolute"],
        "gain": ["gain"],
        "auto_wb": ["white_balance_automatic", "white_balance_temperature_auto"],
        "wb": ["white_balance_temperature"],
    }

    def __init__(self, device):
        if not shutil.which("v4l2-ctl"):
            raise CameraError("v4l2-ctl not found. Install it: sudo apt install v4l-utils")
        self.device = device
        listing = self._run("--list-ctrls")
        present = {line.split()[0] for line in listing.splitlines() if line.strip()}
        self.ctrl = {}
        for key, options in self.NAMES.items():
            self.ctrl[key] = next((n for n in options if n in present), None)
        missing = [k for k, v in self.ctrl.items() if v is None]
        if missing:
            print(f"  warning: this camera has no control for {', '.join(missing)}")

    def _run(self, *args):
        result = subprocess.run(["v4l2-ctl", "-d", self.device, *args],
                                capture_output=True, text=True)
        if result.returncode != 0:
            raise CameraError(f"v4l2-ctl {' '.join(args)} failed: {result.stderr.strip()}")
        return result.stdout

    def _get(self, key):
        name = self.ctrl.get(key)
        if not name:
            return None
        out = self._run(f"--get-ctrl={name}")          # prints "name: value"
        return int(out.split(":")[1])

    def _set(self, key, value):
        name = self.ctrl.get(key)
        if name and value is not None:
            self._run(f"--set-ctrl={name}={int(value)}")

    def read(self):
        """Current values. With auto on, many UVC cameras report what auto picked;
        some only report the last manual value. capture.py checks for that."""
        return {"exposure": self._get("exposure"), "gain": self._get("gain"), "wb": self._get("wb")}

    def lock(self, settings):
        # Switch auto off only when there's a value to hold. Going manual with no
        # value would leave whatever stale manual exposure the camera last had.
        if settings.get("exposure") is not None:
            self._set("auto_exposure", 1)                # manual mode first, or the values are ignored
            self._set("exposure", settings["exposure"])
            self._set("gain", settings.get("gain"))
        if settings.get("wb") is not None:
            self._set("auto_wb", 0)
            self._set("wb", settings["wb"])
        return self.read()

    def unlock(self):
        self._set("auto_exposure", 3)
        self._set("auto_wb", 1)


# ---------------------------------------------------------------------------
# The mock camera
# ---------------------------------------------------------------------------

class MockCamera:
    """
    A fake B0280 looking out at a wide strip of scenery.

    The "world" is the Utah test stitches laid end to end if that folder is
    here (photos aren't kept in git), or else a generated scene of random
    texture and blobs. Each degree of pan slides the view along it by PX_PER_DEG
    pixels, so frames 36 deg apart overlap the way real ones should. If homing is
    wrong, the true angle is wrong, and the frames come out shifted, just like on
    the real rig.
    """

    HFOV_DEG = 55.0
    WIDTH, HEIGHT = 1200, 900               # smaller than real so the laptop run is quick
    PX_PER_DEG = WIDTH / HFOV_DEG
    TRUE_FOCUS = 0.62                       # where on the fake ring (0 to 1) it's sharpest
    AUTO_TARGET = 118                       # mean brightness auto exposure aims for
    BASE_EXPOSURE = 100                     # "correct" exposure for an average scene

    STALE_EXPOSURE = 157                    # what a camera that hides its auto value reports

    def __init__(self, angle_source, ring_source=None, reports_auto=True):
        """
        angle_source: function giving the camera's true pan angle in degrees.
        ring_source: function giving the focus ring position 0..1 (None = in focus).
        reports_auto: False fakes a camera that keeps reporting its stored manual
        exposure while auto is on, which many real USB cameras do.
        """
        self.reports_auto = reports_auto
        self.angle_source = angle_source
        self.ring_source = ring_source
        self.world = self._build_world()
        self.locked = None                  # None = auto exposure; else the locked settings
        self.wb = 4600
        print(f"Mock camera ready: {self.WIDTH} x {self.HEIGHT}, {self.HFOV_DEG:.0f} deg wide")

    SCENERY_FOLDER = HERE / "Utah Photos" / "results"   # optional real photos
    WORLD_WIDTH = 10_000                                # generated scene, in pixels

    def _build_world(self):
        parts = sorted(self.SCENERY_FOLDER.glob("*.jpg"))
        parts = [p for p in parts if p.stem != "comparison"]
        if not parts:
            return self._generated_world()
        strips = []
        for p in parts:
            img = cv2.imread(str(p))
            scale = self.HEIGHT / img.shape[0]
            strips.append(cv2.resize(img, (int(img.shape[1] * scale), self.HEIGHT)))
        return np.hstack(strips)

    def _generated_world(self):
        """Random scenery with detail at every size, so the stitcher and the focus
        metric both have something to grab onto. Same seed = same scene every run."""
        rng = np.random.default_rng(0)
        h, w = self.HEIGHT, self.WORLD_WIDTH
        world = np.zeros((h, w, 3), np.float32)
        for cell, weight in ((4, 0.25), (16, 0.3), (64, 0.25), (256, 0.2)):
            coarse = rng.random((h // cell + 2, w // cell + 2, 3)).astype(np.float32)
            world += weight * cv2.resize(coarse, (w, h), interpolation=cv2.INTER_CUBIC)
        world = np.clip(40 + 170 * world, 0, 255).astype(np.uint8)
        for _ in range(600):                    # sharp-edged blobs give strong corners
            colour = tuple(int(c) for c in rng.integers(0, 256, 3))
            x, y = int(rng.integers(0, w)), int(rng.integers(0, h))
            if rng.random() < 0.5:
                cv2.circle(world, (x, y), int(rng.integers(6, 40)), colour, -1)
            else:
                cv2.rectangle(world, (x, y), (x + int(rng.integers(8, 60)),
                              y + int(rng.integers(8, 60))), colour, -1)
        return world

    def _scene(self):
        """The raw view at the current angle, before exposure and focus."""
        # Pan 0 looks at a point a little in from the left end of the world.
        left_margin = self.HFOV_DEG
        centre = (self.angle_source() + left_margin) * self.PX_PER_DEG
        x0 = int(round(centre - self.WIDTH / 2)) % (self.world.shape[1] - self.WIDTH)
        return self.world[:, x0:x0 + self.WIDTH].astype(np.float32)

    def _auto_exposure(self, scene):
        return self.BASE_EXPOSURE * self.AUTO_TARGET / max(scene.mean(), 1.0)

    def _render(self):
        scene = self._scene()
        exposure = self.locked["exposure"] if self.locked else self._auto_exposure(scene)
        img = np.clip(scene * exposure / self.BASE_EXPOSURE, 0, 255).astype(np.uint8)
        if self.ring_source is not None:
            miss = abs(self.ring_source() - self.TRUE_FOCUS)
            sigma = 12 * miss                        # further from true focus = blurrier
            if sigma > 0.3:
                img = cv2.GaussianBlur(img, (0, 0), sigma)
        return img

    def live_frame(self):
        time.sleep(0.03)                             # ~30 fps, like a real stream
        return self._render()

    def fresh_frame(self):
        return self._render()

    def settle_auto(self, seconds=1.5):
        time.sleep(0.05)

    def read_settings(self):
        if self.locked:
            return dict(self.locked)
        if not self.reports_auto:
            return {"exposure": self.STALE_EXPOSURE, "gain": 0, "wb": self.wb}
        return {"exposure": int(round(self._auto_exposure(self._scene()))), "gain": 0, "wb": self.wb}

    def lock(self, settings):
        self.locked = dict(settings)
        return dict(self.locked)

    def unlock(self):
        self.locked = None

    def close(self):
        pass


class SweepingRing:
    """Fakes a person turning the focus ring slowly back and forth over 0..1."""

    def __init__(self, period_s=6.0):
        self.start = time.monotonic()
        self.period_s = period_s

    def __call__(self):
        t = time.monotonic() - self.start
        return 0.5 - 0.5 * math.cos(2 * math.pi * t / self.period_s)
