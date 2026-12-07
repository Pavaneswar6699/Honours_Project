"""Tests for the SILS experiment tools: noise scaling and ground-truth time alignment (synthetic data).

Run (project root, host):  .venv/bin/python -m pytest -q tests     (numpy needed for the ground-truth tests)
"""
import math

import pytest

from noise_models import scale_sdf


def test_scale_sdf_scales_every_noise_tag():
    sdf = ("<noise><mean>0</mean><stddev>0.0003394</stddev><dynamic_bias_stddev>3.8785e-05</dynamic_bias_stddev>"
           "</noise><noise><stddev> 0.004 </stddev></noise><other>5</other>")
    out, n = scale_sdf(sdf, 10.0)
    assert n == 3
    assert "<stddev>0.003394</stddev>" in out
    assert "<dynamic_bias_stddev>0.00038785</dynamic_bias_stddev>" in out
    assert "<stddev>0.04</stddev>" in out
    assert "<mean>0</mean>" in out and "<other>5</other>" in out   # untouched


def test_scale_sdf_no_tags():
    assert scale_sdf("<model/>", 2.0) == ("<model/>", 0)


np = pytest.importorskip("numpy")
gt = pytest.importorskip("groundtruth")


def _synthetic(a_true=1.0005, c_true=1234.5):
    """A ULog-like dict and CSV rows where t_ulog = a*t_csv + c holds exactly."""
    t_ulog = np.arange(1200.0, 1400.0, 0.01)
    est = np.c_[10 * np.sin(0.05 * t_ulog), 8 * np.cos(0.03 * t_ulog), -5 - np.sin(0.1 * t_ulog)]
    st_t = np.array([1200.0, 1240.0])
    L = {"est_t": t_ulog, "est": est, "st_t": st_t, "arming": np.array([1, 2])}
    rows = []
    for tc in np.arange(0.0, 140.0, 0.05):  # like real logs: starts disarmed (WAIT/PREARM), arms at ~5.5 s
        tu = a_true * tc + c_true
        p = gt.interp3(t_ulog, np.array([tu]), est)[0]
        rows.append({"t_s": f"{tc:.3f}", "x": f"{p[0]:.4f}", "y": f"{p[1]:.4f}", "z": f"{p[2]:.4f}",
                     "arming_state": "2" if tu >= 1240.0 else "1"})
    return L, rows, a_true, c_true


def test_fit_time_map_recovers_rate_and_offset():
    L, rows, a_true, c_true = _synthetic()
    a, c, resid, arm = gt.fit_time_map(rows, L)
    assert arm == 1240.0
    assert abs(a - a_true) <= 1e-3 + 1e-9                          # rate search grid step is 0.001
    assert abs((a * 75.0 + c) - (a_true * 75.0 + c_true)) < 0.05   # mid-run time error < 50 ms
    assert resid < 0.05                                             # metres


def test_leg_geometry_quad():
    rows = [{"phase": "TAKEOFF", "x": "1", "y": "2", "wp_idx": "0", "sp_x": "1", "sp_y": "2", "sp_z": "-5"},
            {"phase": "WAYPOINTS", "x": "1", "y": "2", "wp_idx": "0", "sp_x": "10", "sp_y": "0", "sp_z": "-5"},
            {"phase": "WAYPOINTS", "x": "9", "y": "1", "wp_idx": "1", "sp_x": "10", "sp_y": "10", "sp_z": "-5"}]
    g = gt.leg_geometry(rows)
    assert g[0] is None
    assert g[1] == ((1.0, 2.0), (10.0, 0.0, -5.0))     # leg 0 starts at the arming/takeoff point
    assert g[2] == ((10.0, 0.0), (10.0, 10.0, -5.0))   # leg 1 starts at waypoint 0
    assert not math.isnan(g[2][1][2])


# ---------------------------------------------------------------- batch comparison (experiments/compare_batches.py)
def test_compare_metric_identical_and_tolerances():
    import sys, os
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "experiments"))
    from compare_batches import compare_metric
    same = compare_metric([10.0, 10.0, 10.0], [10.0, 10.0, 10.0])
    assert same["eta_5pct"] == pytest.approx(1.0) and same["diff"] == 0.0
    # difference exactly 5 % of the reference mean -> the paper's pass mark 0.6
    m = compare_metric([10.0, 10.0], [10.5, 10.5])
    assert m["eta_5pct"] == pytest.approx(0.6, abs=1e-9)
    # large run-to-run scatter widens the spread-based tolerance (Kp = 2*std/mean), never below 5 %
    r = [8.0, 12.0, 8.0, 12.0]          # mean 10, std 2.309 -> Kp 0.462
    m = compare_metric(r, [11.0, 11.0, 11.0, 11.0])
    assert m["kp_spread"] == pytest.approx(2 * 2.3094 / 10, abs=1e-3)
    assert m["eta_spread"] > m["eta_5pct"]
    assert m["effect_size_d"] == pytest.approx(1.0 / math.sqrt(3 * 2.3094 ** 2 / 6), abs=1e-3)
    assert compare_metric([], [1.0]) is None
