"""Unit tests for the simulator-independent navigation code (stdlib + pytest; no ROS needed).

Run (project root, host):  python3 -m pytest -q tests
"""
import json
import math
import os

import pytest

import px4_links as links
from uav_common import credibility as cred
from uav_common import geometry as geo
from uav_common.metrics import summarize

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


# ---------------------------------------------------------------- geometry (NED: x north, y east)
def test_wrap_pi_range():
    for a in (-10.0, -math.pi, 0.0, math.pi, 3 * math.pi, 10.0):
        w = geo.wrap_pi(a)
        assert -math.pi <= w < math.pi
        assert math.isclose(math.sin(w), math.sin(a), abs_tol=1e-12)
        assert math.isclose(math.cos(w), math.cos(a), abs_tol=1e-12)


def test_bearing_px4_convention():
    o = (0.0, 0.0)
    assert math.isclose(geo.bearing(o, (1, 0)), 0.0)                 # north
    assert math.isclose(geo.bearing(o, (0, 1)), math.pi / 2)         # east = +90 deg (clockwise)
    assert math.isclose(geo.bearing(o, (0, -1)), -math.pi / 2)       # west


def test_cross_track_sign_and_magnitude():
    a, b = (0.0, 0.0), (10.0, 0.0)                                  # leg heading north
    assert math.isclose(geo.cross_track((5, 2), a, b), 2.0)          # east of a north leg = right = +
    assert math.isclose(geo.cross_track((5, -3), a, b), -3.0)
    assert math.isclose(geo.cross_track((20, 0), a, b), 0.0)         # on the extended line
    assert math.isclose(geo.cross_track((3, 4), a, a), 5.0)          # degenerate leg -> distance to a


def test_reached_uses_separate_h_and_v_radii():
    wp = (10.0, 10.0, -5.0)
    assert geo.reached((10.3, 10.3, -5.4), wp, 0.5, 0.5)
    assert not geo.reached((10.3, 10.3, -5.6), wp, 0.5, 0.5)
    assert not geo.reached((10.5, 10.5, -5.0), wp, 0.5, 0.5)       # 0.707 m horizontally


# ---------------------------------------------------------------- MAVROS frame conversion
def test_ned_enu_round_trip():
    p = (1.0, 2.0, -3.0)
    assert links.ned_to_enu(*p) == (2.0, 1.0, 3.0)
    assert links.enu_to_ned(*links.ned_to_enu(*p)) == p


@pytest.mark.parametrize("ned, enu", [(0.0, math.pi / 2), (math.pi / 2, 0.0), (math.pi, -math.pi / 2)])
def test_yaw_conversion(ned, enu):
    assert math.isclose(geo.wrap_pi(links.yaw_ned_to_enu(ned) - enu), 0.0, abs_tol=1e-12)
    assert math.isclose(geo.wrap_pi(links.yaw_enu_to_ned(links.yaw_ned_to_enu(ned)) - ned), 0.0, abs_tol=1e-12)


def test_yaw_from_quat_pure_yaw():
    yaw = 0.7
    q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
    assert math.isclose(links.yaw_from_quat(*q), yaw, abs_tol=1e-12)


def test_make_link_rejects_unknown():
    assert links.make_link("dds").name == "dds"
    assert links.make_link("mavros").name == "mavros"
    with pytest.raises(ValueError):
        links.make_link("serial")


# ---------------------------------------------------------------- credibility indices (Dai et al. 2019)
def test_f_norm_anchor_points():
    assert math.isclose(cred.f_norm(0.0, 1.0), 1.0)
    assert math.isclose(cred.f_norm(1.0, 1.0), 0.6)                # error == tolerance -> pass mark
    assert cred.f_norm(2.0, 1.0) < 0.6 < cred.f_norm(0.5, 1.0)
    with pytest.raises(ValueError):
        cred.f_norm(1.0, 0.0)


def test_k_e_matches_paper_constant():
    assert math.isclose(cred.k_e(0.6), 0.75)


def test_performance_and_curve_indices():
    assert math.isclose(cred.performance_index(100.0, 105.0), 0.6)  # 5 % off with kp = 5 %
    assert cred.performance_index(0.0, 0.0) == 1.0
    ref = [0.0, 1.0, 2.0, 3.0]
    assert cred.curve_index(ref, ref) == 1.0
    assert math.isclose(cred.curve_index(ref, [y + 0.15 for y in ref]), 0.6)  # 0.15 = 5 % of range 3
    with pytest.raises(ValueError):
        cred.curve_index(ref, ref[:-1])


def test_combine_overall_worst_kp():
    assert math.isclose(cred.combine([0.6, 0.8]), math.sqrt(0.5))
    assert math.isclose(cred.overall({"p": 1.0, "t": 0.6}, {"p": 0.5, "t": 0.5}), math.sqrt(0.68))
    with pytest.raises(ValueError):
        cred.overall({"p": 1.0}, {"p": 0.4})
    assert cred.worst([0.9, 0.4, 0.7]) == 0.4
    assert cred.kp_from_spread([10.0]) == 0.05
    assert math.isclose(cred.kp_from_spread([9.0, 11.0]), 2 * math.sqrt(2) / 10)


# ---------------------------------------------------------------- metrics on a real recovered log
def test_summarize_recovered_fixedwing_run():
    base = os.path.join(ROOT, "logs", "sils", "fw_mavros", "run05")
    if not os.path.exists(base + ".csv"):
        pytest.skip("recovered fw_mavros log not present")
    s = summarize(base + ".csv", base + "_events.json")
    with open(base + "_events.json") as fh:
        ev = json.load(fh)
    assert s["waypoints_total"] == ev["n_waypoints"] == 4
    assert s["waypoints_reached"] == len(ev["events"])
    assert s["cross_track_m"]["n"] > 0
    assert s["cross_track_m"]["max_abs"] >= s["cross_track_m"]["rms"] >= s["cross_track_m"]["mean_abs"] >= 0
