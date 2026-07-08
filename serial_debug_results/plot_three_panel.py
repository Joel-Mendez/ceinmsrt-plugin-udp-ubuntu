#!/usr/bin/env python3
"""
Three-panel plot: time vs frame, pos vs frame, diff(pos) vs frame.

Run with no arguments to generate the four default figures (threads.csv x
right/left, downstream.csv x right/left) from serial_debug's output, saved
as PNGs next to this script and shown interactively if a display is
available.

Usage:
    python3 plot_three_panel.py                          # four default figures
    python3 plot_three_panel.py <csv_path> [--side right|left] [--out out.png]
"""
import argparse
import csv
import os
import sys

import matplotlib.pyplot as plt
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

TIME_COLS = ["time", "arduino_time", "wallclock", "staged_time"]
POS_COLS  = ["pos", "pos_rad", "pos_r", "staged_angle_r", "hip_pos"]

DEFAULT_RUNS = [
    ("threads.csv", "right"),
    ("threads.csv", "left"),
    ("downstream.csv", "right"),
    ("downstream.csv", "left"),
]


def pick_column(fieldnames, candidates, label):
    for c in candidates:
        if c in fieldnames:
            return c
    raise SystemExit(f"Couldn't find a {label} column. Looked for {candidates}, "
                      f"found columns: {fieldnames}")


def load(csv_path, side=None):
    with open(csv_path, newline="") as f:
        reader = csv.DictReader(f)
        fieldnames = reader.fieldnames
        time_col = pick_column(fieldnames, TIME_COLS, "time")
        pos_col  = pick_column(fieldnames, POS_COLS, "position")
        has_side = "side" in fieldnames

        times, pos = [], []
        for row in reader:
            if has_side and side is not None and row["side"] != side:
                continue
            try:
                times.append(float(row[time_col]))
                pos.append(float(row[pos_col]))
            except (ValueError, TypeError):
                continue
    return np.array(times), np.array(pos), time_col, pos_col


def make_figure(csv_path, side, title):
    times, pos, time_col, pos_col = load(csv_path, side)
    if len(times) < 2:
        print(f"skipping {title}: not enough rows loaded (side={side})")
        return None

    frames = np.arange(len(times))
    dpos_frames = np.arange(1, len(pos))
    dpos = np.diff(pos)

    fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=False)

    axes[0].plot(frames, times, lw=1)
    axes[0].set_title(f"{time_col} vs frame")
    axes[0].set_ylabel(time_col)

    axes[1].plot(frames, pos, lw=1)
    axes[1].set_title(f"{pos_col} vs frame")
    axes[1].set_ylabel(pos_col)

    axes[2].plot(dpos_frames, dpos, lw=1)
    axes[2].set_title(f"diff({pos_col}) vs frame")
    axes[2].set_ylabel(f"diff({pos_col})")
    axes[2].set_xlabel("frame")

    for ax in axes:
        ax.grid(True, alpha=0.3)

    fig.suptitle(title)
    fig.tight_layout()
    return fig


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                  formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv_path", nargs="?", default=None)
    ap.add_argument("--side", choices=["right", "left"], default=None,
                     help="filter rows by 'side' column, if present")
    ap.add_argument("--out", default=None, help="save PNG instead of showing interactively")
    args = ap.parse_args()

    if args.csv_path is not None:
        fig = make_figure(args.csv_path, args.side,
                           f"{args.csv_path}" + (f"  (side={args.side})" if args.side else ""))
        if fig is None:
            sys.exit(1)
        if args.out:
            fig.savefig(args.out, dpi=150)
            print(f"saved {args.out}")
        else:
            plt.show()
        return

    # No path given: generate the four default figures.
    any_saved = False
    for fname, side in DEFAULT_RUNS:
        csv_path = os.path.join(SCRIPT_DIR, fname)
        if not os.path.exists(csv_path):
            print(f"skipping {fname} (side={side}): file not found at {csv_path}")
            continue
        out_name = f"{os.path.splitext(fname)[0]}_{side}.png"
        out_path = os.path.join(SCRIPT_DIR, out_name)
        fig = make_figure(csv_path, side, f"{fname}  (side={side})")
        if fig is not None:
            fig.savefig(out_path, dpi=150)
            print(f"saved {out_path}")
            any_saved = True

    if not any_saved:
        sys.exit("No default CSVs found — run serial_debug first, or pass a CSV path explicitly.")

    plt.show()


if __name__ == "__main__":
    main()
