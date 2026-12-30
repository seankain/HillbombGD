"""Handling metrics of one steering input, from a board_sim.gd CSV file.

Reports, for the input that starts at <start> and ends at <end> seconds:
  peak yaw rate             largest |yaw rate| of the direction of travel within the window
  time to 63 %              time from <start> until the yaw rate first reaches 63 % of that peak
  heading change            change of the direction of travel over the window (negative = right turn)
  peak side acceleration    largest |acceleration across the direction of travel| within the window
  airborne ticks            physics steps without ground contact within the window
  skidding ticks            physics steps with the wheels sliding within the window
  turn of the view          angle by which the camera turns per physics step within the window: root mean square, largest
  speed                     at <start> and at the end of the window

The window is 3 s from <start> unless given.

Requires numpy.
Usage: python step_metrics.py <csv> <start> <end> [window]
Example: python step_metrics.py step.csv 12 13.5
"""
import csv
import sys

import numpy as np


def load(path):
    with open(path, newline="") as file:
        rows = list(csv.DictReader(file))
    return {key: np.array([float(row[key]) for row in rows]) for key in rows[0]}


def report(path, start, end, window=3.0):
    data = load(path)
    t = data["t"]
    during = (t >= start) & (t < end)
    within = (t >= start) & (t < start + window)
    rate = np.abs(data["yaw_rate_dps"])
    peak_rate = rate[within].max()
    time_to_63 = t[during][np.argmax(rate[during] >= 0.63 * peak_rate)] - start
    first = np.argmin(np.abs(t - start))
    last = np.argmin(np.abs(t - (start + window)))
    heading = data["yaw_deg"][last] - data["yaw_deg"][first]
    side = np.abs(data["lat_acc"][within]).max()
    airborne = int((data["grounded"][within] == 0).sum())
    skidding = int(data["skidding"][within].sum()) if "skidding" in data else None

    print(path)
    print(f"  peak yaw rate          : {peak_rate:7.1f} deg/s")
    print(f"  time to 63 %           : {time_to_63:7.3f} s")
    print(f"  heading change         : {heading:7.1f} deg in {window:g} s")
    print(f"  peak side acceleration : {side:7.2f} m/s^2 ({side / 9.8:.2f} g)")
    print(f"  airborne ticks         : {airborne:7d}")
    if skidding is not None:
        print(f"  skidding ticks         : {skidding:7d}")
    if "view_turn_deg" in data:
        turn = data["view_turn_deg"][within]
        print(f"  turn of the view       : {np.sqrt((turn ** 2).mean()):7.3f} deg per tick, at most {turn.max():.3f}")
    print(f"  speed                  : {data['speed'][first]:7.2f} -> {data['speed'][last]:.2f} m/s")


if __name__ == "__main__":
    if len(sys.argv) < 4:
        sys.exit(__doc__)
    report(sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]) if len(sys.argv) > 4 else 3.0)
