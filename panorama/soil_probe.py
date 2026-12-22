"""
Take one soil reading at a site: raise the probe to its switch, push it in, let it
settle, average a few readings, pull it back out, and save the result.

    python soil_probe.py --mock                 no hardware needed
    python soil_probe.py --depth 80 --site A    on the rover
    python soil_probe.py --home                 just raise it (do this before driving)

Results are added to captures/soil.csv, one row per push.

After pulling out it compares where the switch was with where it should have been.
If the probe hit a rock, the motor skipped steps and that gap shows how far short
it stopped. The saved depth is corrected for it.

Ctrl-C stops the motor and leaves the probe where it is. Run with --home to raise it.
"""
import argparse
import csv
import sys
import time
from datetime import datetime
from pathlib import Path

from capture_link import FeatherLink, LinkError, MockFeather

OUT = Path(__file__).resolve().parent / "captures" / "soil.csv"
COLUMNS = ["time", "site", "asked_mm", "reached_mm", "soilC", "vwc_pct", "raw", "vwc_spread", "readings"]
SLIP_OK_MM = 1.0


def slip_of(reply):
    return float(reply.split()[-1])              # "PROBE HOME slip 0.02"


def read_soil(link, count, gap_s):
    """Average `count` good readings. A missed one is skipped; none at all is an error."""
    good = []
    for i in range(count):
        if i:
            time.sleep(gap_s)
        try:
            good.append([float(x) for x in link.send("SOIL").split()[1:]])
        except LinkError as e:
            print("  missed one:", e)
    if not good:
        raise LinkError("The soil probe never answered. Check its cable.")
    temp, vwc, raw = (sum(col) / len(good) for col in zip(*good))
    waters = [g[1] for g in good]
    return temp, vwc, raw, max(waters) - min(waters), len(good)


def pull_out(link):
    """Raise to the switch. If steps were lost on the way up, the first try stops
    short of the switch, so try once more: the second one searches the full travel.
    Returns the slip in mm, or None if it is out but the depth can't be checked."""
    try:
        return slip_of(link.send("PROBE HOME"))
    except LinkError as e:
        if "NO_SWITCH" not in str(e):
            raise
        print("  didn't reach the switch, trying once more")
        link.send("PROBE HOME")
        print("  it is out now, but it lost count, so the depth isn't checked")
        return None


def measure(link, depth, site, settle_s=5.0, count=5, gap_s=1.0, out=OUT):
    print("Raising to the switch...")
    link.send("PROBE HOME")
    print(f"Pushing to {depth:.0f} mm...")
    link.send(f"PROBE DOWN {depth:.2f}")
    print(f"Settling {settle_s:.0f} s, then reading {count} times...")
    time.sleep(settle_s)
    problem = None
    try:
        reading = read_soil(link, count, gap_s)
    except LinkError as e:                       # still pull it out before giving up
        problem = e
    print("Pulling out...")
    slip, stuck = None, None
    try:
        slip = pull_out(link)
    except (LinkError, KeyboardInterrupt) as e:  # the reading is still good: save it first
        stuck = e
    if problem:
        raise stuck or problem

    # reached_mm stays empty if it never got back to the switch: nothing checked the depth.
    reached = None if slip is None else depth - max(0.0, slip)
    temp, vwc, raw, spread, n = reading
    if slip is not None and slip < -SLIP_OK_MM:
        print(f"WARNING: the motor lost {-slip:.1f} mm on the way up. The depth is fine, but it "
              "pulled hard. Check for a jam before the next push.")
    elif slip is not None and slip > SLIP_OK_MM:
        print(f"WARNING: the motor lost {slip:.1f} mm. It probably hit something hard; "
              f"it reached about {reached:.0f} mm, not {depth:.0f}.")
    row = [datetime.now().isoformat(timespec="seconds"), site, f"{depth:.1f}", "" if reached is None else f"{reached:.1f}",
           f"{temp:.2f}", f"{vwc:.2f}", f"{raw:.0f}", f"{spread:.2f}", n]
    out.parent.mkdir(parents=True, exist_ok=True)
    new = not out.exists()
    with open(out, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(COLUMNS)
        w.writerow(row)
    print(f"Soil at {depth if reached is None else reached:.0f} mm: {temp:.1f} C, "
          f"{vwc:.1f}% water. Saved to {out}")
    if stuck:
        raise stuck
    return dict(zip(COLUMNS, row))


def main():
    p = argparse.ArgumentParser(description="Push the soil probe in, read it, pull it out.")
    p.add_argument("--mock", action="store_true", help="no hardware, fake Feather")
    p.add_argument("--port", help="the Feather's data port, if it isn't found on its own")
    p.add_argument("--depth", type=float, default=80.0, help="mm below the switch, 2 to 85")
    p.add_argument("--site", default="", help="a label saved with the reading")
    p.add_argument("--settle", type=float, default=5.0, help="seconds to wait before reading")
    p.add_argument("--home", action="store_true", help="only raise the probe")
    args = p.parse_args()

    link = None
    try:
        link = MockFeather() if args.mock else FeatherLink(args.port)
        if args.home:
            print("Raised.", link.send("PROBE HOME"))
        else:
            out = OUT.with_name("soil-mock.csv") if args.mock else OUT     # never mix fake with real
            measure(link, args.depth, args.site, args.settle, out=out)
        return 0
    except KeyboardInterrupt:
        print("\nStopping the motor.")
        try:
            print(link.send("PROBE STOP") if link else "")
        except LinkError as e:
            print("NO ANSWER TO STOP. Use the E-stop.", e)
        return 1
    except LinkError as e:
        print("FAILED:", e)
        print("The probe may still be in the ground. Before driving: python soil_probe.py --home")
        return 1
    finally:
        if link:
            link.close()


if __name__ == "__main__":
    sys.exit(main())
