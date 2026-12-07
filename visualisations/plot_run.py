#!/usr/bin/env python3
"""Plot one SILS/HILS run log (CSV written by the waypoint nodes) as a 4-panel figure.

Usage (project root, host; needs matplotlib):
    python3 visualisations/plot_run.py logs/sils/<batch>/run01.csv [--out results/run01.png]

Panels: ground track (east vs north) with waypoints, height above the arming point, cross-track error and
heading error during the WAYPOINTS phase. Positions are PX4's estimate (local NED, as logged); for true
positions see experiments/sils/groundtruth.py.
"""
import argparse
import csv
import math
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

TRACK = "#257de0"   # categorical slot 1 (dataviz reference palette)
REF = "#6b6b6b"     # reference / setpoint: neutral, recessive
INK = "#1f1f1f"


def load(path):
    with open(path, newline="") as fh:
        rows = list(csv.DictReader(fh))
    if not rows:
        raise SystemExit(f"{path}: empty log")
    return rows


def fnum(v):
    return float(v) if v not in ("", None) else math.nan


def waypoints(rows):
    """Distinct setpoints commanded during WAYPOINTS, in order (north, east, down)."""
    out = []
    for r in rows:
        if r["phase"] != "WAYPOINTS":
            continue
        p = (round(fnum(r["sp_x"]), 2), round(fnum(r["sp_y"]), 2), round(fnum(r["sp_z"]), 2))
        if not out or out[-1] != p:
            out.append(p)
    return out


def style(ax, title, xlabel, ylabel):
    ax.set_title(title, loc="left", fontsize=10, color=INK)
    ax.set_xlabel(xlabel, fontsize=9)
    ax.set_ylabel(ylabel, fontsize=9)
    ax.grid(True, color="#e6e6e6", linewidth=0.6)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.tick_params(labelsize=8)


def plot(rows, title, out):
    t = [fnum(r["t_s"]) for r in rows]
    n = [fnum(r["x"]) for r in rows]
    e = [fnum(r["y"]) for r in rows]
    wps = waypoints(rows)
    # ground reference = z when the vehicle left PREARM (the node's start_z); fall back to the first row
    z0 = next((fnum(rows[i - 1]["z"]) for i in range(1, len(rows))
               if rows[i - 1]["phase"] == "PREARM" and rows[i]["phase"] != "PREARM"), fnum(rows[0]["z"]))
    h = [z0 - fnum(r["z"]) for r in rows]
    wp_rows = [r for r in rows if r["phase"] == "WAYPOINTS"]
    tw = [fnum(r["t_s"]) for r in wp_rows]

    fig, axs = plt.subplots(2, 2, figsize=(11, 8), constrained_layout=True)
    ax = axs[0][0]
    ax.plot(e, n, color=TRACK, linewidth=2, label="flown (estimate)")
    if wps:
        ax.plot([w[1] for w in wps], [w[0] for w in wps], color=REF, linestyle="--", linewidth=1.2,
                marker="o", markersize=8, label="waypoints")
        for i, w in enumerate(wps):
            ax.annotate(f"WP{i}", (w[1], w[0]), textcoords="offset points", xytext=(6, 6), fontsize=8, color=INK)
    ax.set_aspect("equal", adjustable="datalim")
    ax.legend(fontsize=8, frameon=False)
    style(ax, "Ground track", "east [m]", "north [m]")

    ax = axs[0][1]
    ax.plot(t, h, color=TRACK, linewidth=2)
    style(ax, "Height above arming point", "time [s]", "height [m]")

    ax = axs[1][0]
    ax.plot(tw, [fnum(r["xtrack"]) for r in wp_rows], color=TRACK, linewidth=2)
    ax.axhline(0, color=REF, linewidth=0.8)
    style(ax, "Cross-track error (signed distance from leg line)", "time [s]", "cross-track [m]")

    ax = axs[1][1]
    ax.plot(tw, [math.degrees(fnum(r["yaw_err"])) for r in wp_rows], color=TRACK, linewidth=2)
    ax.axhline(0, color=REF, linewidth=0.8)
    style(ax, "Heading error (setpoint - actual)", "time [s]", "heading error [deg]")

    fig.suptitle(title, fontsize=11, color=INK)
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--out", help="PNG path (default: next to the CSV)")
    a = ap.parse_args()
    out = a.out or a.csv[:-4] + ".png"
    print("wrote", plot(load(a.csv), os.path.relpath(a.csv), out))


if __name__ == "__main__":
    main()
