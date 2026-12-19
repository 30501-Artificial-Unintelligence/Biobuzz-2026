"""Run with Python 3 and one or more incremental-*.csv paths or a directory."""
import csv
import sys
from pathlib import Path
from statistics import median


def summarize(path):
    with path.open(newline="") as stream:
        reader = csv.DictReader(stream)
        rows = list(reader)
    print(path.name)
    if not rows or rows[-1].get("event") != "Done":
        print("  Skipping incomplete run", rows[-1].get("fault", "") if rows else "")
        return
    groups = {}
    for row in rows[:-1]:
        groups.setdefault(int(row["leg"]), []).append(row)
    errors = []
    for leg, samples in groups.items():
        mode = samples[0]["mode"]
        if mode == "FRICTION":
            # Compare position across each plateau to avoid noisy velocity estimates.
            direction = 1 if leg == 0 else -1
            plateaus = {}
            for row in samples:
                plateaus.setdefault(int(float(row["leg_s"])*4), []).append(row)
            moving = []
            for index, block in plateaus.items():
                span = float(block[-1]["leg_s"]) - float(block[0]["leg_s"])
                delta = float(block[-1]["angle_deg"]) - float(block[0]["angle_deg"])
                if span >= .15 and direction*delta >= .5:
                    moving.append((index, abs(float(block[0]["open_loop"]))))
            # Support both the original 0.5 s peak and the new 1 s peak.
            maximum = max(abs(float(row["open_loop"])) for row in samples)
            peak = [i for i, block in plateaus.items() if abs(float(block[0]["open_loop"])) == maximum]
            split = (min(peak) + max(peak) + 1) // 2 if peak else 30
            up = [u for i, u in moving if i < split]
            down = [u for i, u in moving if i >= split and u > 0]
            print("  %s first rising / last falling power" % ("CCW" if leg == 0 else "CW"),
                  round(up[0], 3) if up else "none", round(down[-1], 3) if down else "none")
        elif mode == "VELOCITY":
            speeds = [float(r["velocity_dps"]) for r in samples if .65 <= float(r["leg_s"]) < 1.25]
            if speeds:
                print("  %+.3f -> %+.1f deg/s" % (float(samples[0]["open_loop"]), median(speeds)))
        elif mode in ("PID", "STEPS"):
            error = abs(float(samples[-1]["error_deg"]))
            errors.append(error)
            print("  leg %2d target %+6.1f final absolute error %.2f deg" %
                  (leg+1, float(samples[0]["target_deg"]), error))
        else:
            print("  Jog displacement %.2f deg" %
                  (float(samples[-1]["angle_deg"]) - float(samples[0]["angle_deg"])))
    if errors:
        print("  Median %.2f deg, worst %.2f deg (includes returns)" % (median(errors), max(errors)))


if __name__ == "__main__":
    for arg in sys.argv[1:]:
        source = Path(arg)
        for file in sorted(source.glob("incremental-*.csv")) if source.is_dir() else [source]:
            summarize(file)
