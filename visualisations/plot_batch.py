#!/usr/bin/env python3
"""Overlay all runs of one batch: ground tracks + |cross-track error| over time.

Usage (project root, host; needs matplotlib). run_batch.py calls this automatically:
    python3 visualisations/plot_batch.py <batch>            -> results/<batch>_overlay.png
    python3 visualisations/plot_batch.py <batch> --per-run  -> also logs/sils/<batch>/runNN.png

Run colours follow the fixed categorical order of the dataviz reference palette (slot 1..8, never cycled);
batches with more than 8 runs are drawn in one neutral colour with no per-run legend.
"""
import argparse
import glob
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plot_run import INK, REF, fnum, load, plot as plot_one, style, waypoints  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("batch")
    ap.add_argument("--per-run", action="store_true")
    a = ap.parse_args()
    paths = sorted(glob.glob(os.path.join(ROOT, "logs", "sils", a.batch, "run[0-9]*.csv")))
    if not paths:
        raise SystemExit(f"no run CSVs in logs/sils/{a.batch}")
    many = len(paths) > len(SERIES)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5.5), constrained_layout=True)
    wps = None
    for i, p in enumerate(paths):
        rows = load(p)
        tag = os.path.basename(p)[:-4]
        col = "#7a7a7a" if many else SERIES[i]
        lab = None if many else tag
        alpha = 0.6 if many else 0.9
        ax1.plot([fnum(r["y"]) for r in rows], [fnum(r["x"]) for r in rows], color=col, linewidth=1.5,
                 alpha=alpha, label=lab)
        wr = [r for r in rows if r["phase"] == "WAYPOINTS"]
        if wr:
            t0 = fnum(wr[0]["t_s"])
            ax2.plot([fnum(r["t_s"]) - t0 for r in wr], [abs(fnum(r["xtrack"])) for r in wr], color=col,
                     linewidth=1.5, alpha=alpha, label=lab)
        wps = wps or waypoints(rows)
        if a.per_run:
            plot_one(rows, f"{a.batch} / {tag}", p[:-4] + ".png")
    if wps:
        ax1.plot([w[1] for w in wps], [w[0] for w in wps], color=REF, linestyle="--", linewidth=1.2, marker="o",
                 markersize=8, label="waypoints")
    ax1.set_aspect("equal", adjustable="datalim")
    style(ax1, "Ground tracks (PX4 estimate)", "east [m]", "north [m]")
    style(ax2, "|Cross-track error| during waypoint phase", "time since first waypoint active [s]",
          "|cross-track| [m]")
    ax1.legend(fontsize=8, frameon=False)
    if not many:
        ax2.legend(fontsize=8, frameon=False)
    fig.suptitle(f"{a.batch}: {len(paths)} runs", fontsize=11, color=INK)
    out = os.path.join(ROOT, "results", a.batch + "_overlay.png")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    fig.savefig(out, dpi=150)
    print("wrote", os.path.relpath(out, ROOT))


if __name__ == "__main__":
    main()
