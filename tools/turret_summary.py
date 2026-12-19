"""Run python tools/turret_summary.py turret-....csv to print one CSV row per attempt.

Redirect stdout to a DIFFERENT file for a spreadsheet. Times are milliseconds.
Velocity is signed CCW positive. A velocity run starts from rest, so a zero speed
may mean the servo never broke away. Only fit kV to moving, settled runs.
"""
import csv
import itertools
import statistics
import sys


def number(row, key):
    return float(row[key])


def angle(row):
    return number(row, "actual_deg")


def time(row):
    return number(row, "time_ms")


def speed(rows):
    # Endpoint slope over a window reduces encoder quantization noise.
    if len(rows) < 2 or time(rows[-1]) <= time(rows[0]):
        return None
    return 1000 * (angle(rows[-1]) - angle(rows[0])) / (time(rows[-1]) - time(rows[0]))


def velocity_metrics(run, coast, direction):
    t0 = time(run[0])
    first_move = next((time(r) - t0 for r in run
                       if (angle(r) - angle(run[0])) * direction >= 0.8), None)
    tail = [r for r in run if time(r) >= time(run[-1]) - 300]
    initial = [r for r in run if time(r) - t0 <= 200]
    accel = None
    if len(initial) >= 2 and time(initial[-1]) > t0:
        accel = 1000 * (number(initial[-1], "velocity_deg_s")
                        - number(initial[0], "velocity_deg_s")) / (time(initial[-1]) - t0)
    result = dict(start_delay_ms=first_move, tail_deg_s=speed(tail), initial_accel_deg_s2=accel)
    if coast:
        result["stop_distance_deg"] = max(direction * (angle(r) - angle(coast[0])) for r in coast)
        last_moving = max((i for i, r in enumerate(coast)
                           if abs(angle(r) - angle(coast[-1])) > 0.5), default=-1)
        stop = time(coast[last_moving + 1]) - time(coast[0])
        result["stop_ms"] = stop
        if stop and result["tail_deg_s"] is not None:
            result["avg_decel_deg_s2"] = abs(result["tail_deg_s"]) * 1000 / stop
    return result


def step_metrics(rows, direction):
    t0 = time(rows[0])
    target = number(rows[0], "target_deg")
    start = angle(rows[0])
    span = target - start
    if abs(span) < 0.001:
        return {}

    def crossing(fraction):
        return next((time(r) for r in rows if (angle(r) - start) / span >= fraction), None)

    lo, hi = crossing(0.1), crossing(0.9)
    # Count target crossings only when both excursions exceed 1 degree.
    side, crossings, last_outside = 0, 0, -1
    for i, r in enumerate(rows):
        delta = angle(r) - target
        if abs(delta) > 1:
            new_side = 1 if delta > 0 else -1
            if side and side != new_side:
                crossings += 1
            side, last_outside = new_side, i
    settle = None
    if last_outside + 1 < len(rows):
        inside = time(rows[last_outside + 1])
        if time(rows[-1]) - inside >= 300:
            settle = inside - t0
    tail = [angle(r) for r in rows if time(r) >= time(rows[-1]) - 200]
    return dict(rise_10_90_ms=hi - lo if hi is not None and lo is not None else None,
                overshoot_deg=max(0, max(direction * (angle(r) - target) for r in rows)),
                settle_1deg_ms=settle, final_error_deg=target - statistics.mean(tail),
                crossings=crossings, peak_deg_s=max(abs(number(r, "velocity_deg_s")) for r in rows))


def pulse_metrics(phases, direction):
    # Median stationary endpoints reject isolated glitches at the encoder wrap.
    rest, coast = phases["REST"], phases["COAST"]
    def endpoint(rows):
        return statistics.median(angle(r) for r in rows if time(r) >= time(rows[-1]) - 150)
    start = endpoint(rest)
    delta = endpoint(coast) - start
    return dict(applied_ms=number(coast[0], "applied_ms"), pulse_delta_deg=delta,
                travel_along_command_deg=direction * delta)


def summarize(rows):
    first = rows[0]
    result = {k: first[k] for k in ("attempt", "mode", "trial", "rep", "direction", "profile")}
    result["status"] = rows[-1]["event"] or "INCOMPLETE"
    phases = {}
    for row in rows:
        if row["event"] in ("SETTLED", "TIMEOUT"):
            result["step_result"] = row["event"]
        if not row["event"]:
            phases.setdefault(row["phase"], []).append(row)
    direction = int(first["direction"])
    if first["mode"] != "FRICTION":
        result["request"] = first["request"]
    if "DOWN" in phases:
        result["breakaway"] = abs(number(phases["DOWN"][0], "request"))
        if "COAST" in phases:
            # The lower bound is the first slow step. No upper estimate if
            # even the confirmation at breakaway power failed to sustain.
            slow = abs(number(phases["DOWN"][-1], "request"))
            result["first_slow"] = slow
            if slow < result["breakaway"]:
                result["last_sustained"] = slow + 0.005
    if first["mode"] == "PULSE":
        result["pulse_ms"] = first["pulse_ms"]
        if result["status"] == "COMPLETE" and all(k in phases for k in ("REST", "RUN", "COAST")):
            result.update(pulse_metrics(phases, direction))
        return result
    if "RUN" in phases and "COAST" in phases:
        result.update(velocity_metrics(phases["RUN"], phases["COAST"], direction))
    if "STEP" in phases:
        result.update(step_metrics(phases["STEP"], direction))
        # Reporting thresholds only. Keep the original settling test.
        if "step_result" in result:
            error = abs(number(phases["STEP"][-1], "error_deg"))
            for bound in (2, 2.5, 3):
                result["end_within_%s_deg" % bound] = int(error <= bound)
    return result


def main(path):
    with open(path, newline="") as file:
        groups = itertools.groupby(csv.DictReader(file), key=lambda r: r["attempt"])
        summaries = [summarize(list(group)) for _, group in groups]
    if not summaries:
        raise SystemExit("No samples in file")
    columns = list(dict.fromkeys(key for row in summaries for key in row))
    out = csv.DictWriter(sys.stdout, fieldnames=columns)
    out.writeheader()
    for row in summaries:
        out.writerow({k: round(v, 4) if isinstance(v, float) else v for k, v in row.items()})


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("Usage: python tools/turret_summary.py INPUT.csv")
    main(sys.argv[1])
