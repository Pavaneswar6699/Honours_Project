#!/usr/bin/env python3
"""Compare SILS conditions per vehicle: mean ± std over runs of key metrics, from results/<batch>_*.json.

Usage (project root, host):
    python3 visualisations/plot_campaign.py                     -> results/campaign_quadrotor.png, results/campaign_fixedwing.png
Batches and labels are listed in GROUPS below; a batch without results is skipped with a message.
True-state metrics come from results/<batch>_truth_aggregate.json (groundtruth.py), mission time and completion
from results/<batch>_aggregate.json.
"""
import json
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
BAR = "#257de0"   # one series per panel -> one colour (dataviz reference palette slot 1)
INK = "#1f1f1f"
GROUPS = {
    "quadrotor": [("quad_wind0", "nominal"), ("quad_wind5E", "wind 5 m/s"), ("quad_noise10", "noise ×10"),
                  ("quad_wind5E_baro", "wind 5 m/s\nbaro height ref."), ("quad_sih", "SIH model")],
    "fixedwing": [("fw_wind0", "nominal"), ("fw_mavros", "MAVROS link"), ("fw_inflight_wind0", "airspeed off"),
                  ("fw_inflight_wind5E", "airspeed off\n+ wind 5 m/s"), ("fw_inflight_noise10", "airspeed off\n+ noise ×10"),
                  ("fw_sih", "SIH model")],
}
PANELS = [  # (source, key, title)
    ("agg", "mission_time_s", "Mission time [s]"),
    ("truth", "cross_track_true_after_leg1_mean_abs_m", "True cross-track error, mean |·| [m]"),
    ("truth", "altitude_err_true_after_leg1_mean_abs_m", "True altitude error, mean |·| [m]"),
    ("truth", "est_error_vertical_mean_abs_m", "Height estimation error, mean |·| [m]"),
]


def load(batch):
    out = {}
    for src, suffix in (("agg", "_aggregate.json"), ("truth", "_truth_aggregate.json")):
        p = os.path.join(ROOT, "results", batch + suffix)
        if os.path.exists(p):
            with open(p) as fh:
                out[src] = json.load(fh)
    return out


def main():
    for vehicle, batches in GROUPS.items():
        data = [(b, lab, load(b)) for b, lab in batches]
        data = [(b, lab, d) for b, lab, d in data if "agg" in d]
        missing = [b for b, _ in batches if b not in [x[0] for x in data]]
        if missing:
            print(f"{vehicle}: no results yet for {', '.join(missing)} (skipped)")
        if not data:
            continue
        # 2 x 2 panels, width scaled with the number of bars so tick labels and value labels do not collide
        w = max(5.5, 1.15 * len(data))
        fig, axs = plt.subplots(2, 2, figsize=(2 * w, 8.4), constrained_layout=True)
        for ax, (src, key, title) in zip(axs.flat, PANELS):
            labels, means, stds = [], [], []
            for b, lab, d in data:
                v = d.get(src, {}).get(key) or {}
                n = d["agg"].get("completed_runs"), d["agg"].get("requested_runs")
                labels.append(f"{lab}\n({n[0]}/{n[1]})")
                means.append(v.get("mean") if v.get("mean") is not None else float("nan"))
                stds.append(v.get("std") or 0.0)
            x = range(len(labels))
            ax.bar(x, means, yerr=stds, color=BAR, width=0.6, capsize=4, error_kw={"ecolor": INK, "elinewidth": 1})
            for xi, m in zip(x, means):
                if m == m:
                    ax.annotate(f"{m:.2f}", (xi, 0), textcoords="offset points", xytext=(0, 4), ha="center",
                                va="bottom", fontsize=8, color="white", fontweight="bold")
            ax.set_xticks(list(x), labels, fontsize=8)
            ax.set_title(title, loc="left", fontsize=9.5, color=INK)
            ax.grid(True, axis="y", color="#e6e6e6", linewidth=0.6)
            ax.set_axisbelow(True)
            for s in ("top", "right"):
                ax.spines[s].set_visible(False)
            ax.tick_params(axis="y", labelsize=8)
        fig.suptitle(f"{vehicle} SILS: mean ± std over runs (completed/requested in brackets)", fontsize=11,
                     color=INK)
        out = os.path.join(ROOT, "results", f"campaign_{vehicle}.png")
        fig.savefig(out, dpi=150)
        plt.close(fig)
        print("wrote", os.path.relpath(out, ROOT))


if __name__ == "__main__":
    main()
