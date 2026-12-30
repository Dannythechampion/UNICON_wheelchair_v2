"""Unit tests for:
- Patch 2: Multi-detour replanning, original_station projection, and cooldown/no-deadlock
- Patch 3: Widest-first OBSTACLE_RADIUS_M (0.90, 0.75, 0.60) + min-radius Safety validation
- Patch 4: 1.0 s (5-sample, 0.60 fraction) static confirmation & immediate dynamic unlatch
"""
import importlib.util
import json
import math
import sys
import threading
import types
from pathlib import Path

import numpy as np
import pytest


PID_SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
LOC_SCRIPTS = Path(__file__).resolve().parents[2] / "static_livox_localization" / "scripts"
REPO_ROOT = Path(__file__).resolve().parents[3]
ROUTE_DIR = REPO_ROOT / "routes" / "route2_manual_20261031"

for p in (str(PID_SCRIPTS), str(LOC_SCRIPTS)):
    if p not in sys.path:
        sys.path.insert(0, p)

import pid_static_window as sw
import replan_path as rp
from ff_pid_core import Route
from pid_occupancy_geometry import OccupiedCells


# --- 1. StaticVoteWindow (Patch 4) ---

def test_static_window_confirms_at_5_samples_and_60_percent():
    assert sw.STATIC_MIN_SAMPLES == 5
    assert sw.STATIC_FRACTION == pytest.approx(0.60)

    win = sw.StaticVoteWindow()
    # 4 samples is not enough (< 5)
    for k in range(4):
        win.add(10.0 + k * 0.2, [(42, "static", 3.5)])
    assert win.confirmed() is None

    # 5th sample -> 5/5 static -> confirmed at 1.0 s!
    win.add(10.8, [(42, "static", 3.5)])
    assert win.confirmed() == 42


def test_static_window_rejects_moving_pedestrian_with_2_of_5_static():
    win = sw.StaticVoteWindow()
    seq = ["unknown", "static", "static", "unknown", "unknown"]
    for k, m in enumerate(seq):
        win.add(20.0 + k * 0.2, [(7, m, 3.2)])
    # 2/5 = 0.40 < 0.60 -> must NOT confirm
    assert win.confirmed() is None


def test_static_window_rejects_confirmation_when_latest_sample_is_moving():
    win = sw.StaticVoteWindow()
    # 4 static followed by 1 moving (4/5 = 0.80, but latest is moving!)
    seq = ["static", "static", "static", "static", "moving"]
    for k, m in enumerate(seq):
        win.add(30.0 + k * 0.2, [(9, m, 3.0)])
    assert win.confirmed() is None


def test_static_window_unlatches_immediately_when_pedestrian_resumes_moving():
    win = sw.StaticVoteWindow()
    for k in range(5):
        win.add(40.0 + k * 0.2, [(100, "static", 3.8)])
    assert win.confirmed() == 100

    # Pedestrian starts walking again -> immediate unlatch on the very next frame!
    win.add(41.0, [(100, "moving", 3.7)])
    assert win.latched_id is None
    assert win.confirmed() is None

    # If they stop again, they must earn a fresh 5-sample static window (not 1 frame)
    for k in range(3):
        win.add(41.2 + k * 0.2, [(100, "static", 3.6)])
    assert win.confirmed() is None
    win.add(41.8, [(100, "static", 3.6)])  # 4 static + 1 moving = 5 total (0.80 >= 0.60)
    assert win.confirmed() == 100


# --- 2. Widest-first OBSTACLE_RADIUS_M & fallback (Patch 3) ---

class _SyntheticCorridorMask:
    """Straight drivable corridor along x in [0, 30], y in [-half_w, +half_w]."""
    def __init__(self, half_w=3.0, res=0.10):
        self.resolution = res
        self.origin = (-1.0, -5.0)
        h = int(round(10.0 / res))
        w = int(round(32.0 / res))
        rows, cols = np.indices((h, w))
        x = self.origin[0] + cols * res
        y = self.origin[1] + (h - 1 - rows) * res
        self.free = (x >= 0.0) & (x <= 30.0) & (np.abs(y) <= half_w)
        # Approximate clearance to corridor side boundaries
        self.clearance = np.where(
            self.free,
            np.minimum(np.minimum(x, 30.0 - x), half_w - np.abs(y)),
            0.0,
        )

    def _cells(self, xy):
        pts = np.asarray(xy, dtype=float)
        cols = np.rint((pts[:, 0] - self.origin[0]) / self.resolution).astype(int)
        rows = self.free.shape[0] - 1 - np.rint(
            (pts[:, 1] - self.origin[1]) / self.resolution).astype(int)
        h, w = self.free.shape
        valid = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
        return rows, cols, valid

    def clearance_many(self, xy):
        r, c, valid = self._cells(xy)
        out = np.zeros(len(r), dtype=float)
        out[valid] = self.clearance[r[valid], c[valid]]
        return out

    def segment_is_contained(self, a, b):
        seg = rp.sample_line(a, b, self.resolution / 4.0)
        r, c, valid = self._cells(seg)
        return bool(valid.all() and self.free[r, c].all())

    def paths_are_contained(self, paths):
        res = []
        for path in paths:
            ok = all(self.segment_is_contained(a, b) for a, b in zip(path[:-1], path[1:]))
            res.append(ok)
        return np.asarray(res, dtype=bool)


def _make_straight_route(length=25.0, step=0.5):
    xs = np.arange(0.0, length + 1e-6, step)
    wps = [{"x": float(x), "y": 0.0, "z": 0.0, "yaw_deg": 0.0} for x in xs]
    return Route({
        "route_key": "A_to_D5",
        "frame": "map",
        "reference_point": "chair_centre",
        "body_frame_profile": "builtin",
        "chair_centre_in_body_xyz": [0.0, 0.0, 0.0],
        "count": len(wps),
        "waypoints": wps,
    })


def _make_occupancy_box(obj_id, cx, cy, half_x=0.2, half_y=0.2, cell_m=0.2):
    cells = []
    gx0 = int(math.floor((cx - half_x) / cell_m))
    gx1 = int(math.floor((cx + half_x) / cell_m))
    gy0 = int(math.floor((cy - half_y) / cell_m))
    gy1 = int(math.floor((cy + half_y) / cell_m))
    for gx in range(gx0, gx1 + 1):
        for gy in range(gy0, gy1 + 1):
            cells.append([gx, gy])
    return {
        "status": "OK",
        "frame": "map",
        "stamp": 100.0,
        "cell_m": cell_m,
        "objects": [{"id": obj_id, "cells": cells}],
    }


def test_obstacle_radius_order_is_widest_first_and_gives_wide_detour():
    assert rp.OBSTACLE_RADIUS_M == (0.90, 0.75, 0.60)
    route = _make_straight_route()
    mask = _SyntheticCorridorMask(half_w=3.0)
    occ = _make_occupancy_box(1, cx=6.0, cy=0.0, half_x=0.2, half_y=0.2)
    cells = OccupiedCells(occ)

    meta = rp.replan(route, mask, pose=(2.0, 0.0, 0.0), station=2.0,
                     objects=[], occupancy=occ, blocking_id=1)
    detour_xy = np.asarray([[w["x"], w["y"]] for w in meta["waypoints"]], dtype=float)
    # Must satisfy the widest 0.90 m clearance radius in a wide corridor
    assert cells.free(detour_xy, 0.90).all()
    # And Safety's min(OBSTACLE_RADIUS_M) check also accepts it
    assert rp.checked_path(mask, detour_xy, (2.0, 0.0, 0.0), cells,
                           min(rp.OBSTACLE_RADIUS_M), rp.MASK_RESERVE_M)


def test_obstacle_radius_falls_back_to_060_in_narrow_corridor_and_safety_accepts():
    # Corridor half-width = 1.45 m, mask reserve = 0.30 m -> max |y| = 1.15 m.
    # Obstacle centred at y=-0.20 (half_y=0.2 -> top edge ~0.0, cell centre ~0.10):
    # At radius=0.90: 0.10 + 0.90 + 0.141 = 1.141 -> tight/blocked around corridor edge;
    # At radius=0.60: 0.10 + 0.60 + 0.141 = 0.841 < 1.15 -> cleanly feasible!
    route = _make_straight_route()
    mask = _SyntheticCorridorMask(half_w=1.40)  # max |y| = 1.10 m
    occ = _make_occupancy_box(1, cx=6.0, cy=-0.10, half_x=0.15, half_y=0.15)
    cells = OccupiedCells(occ)

    meta = rp.replan(route, mask, pose=(2.0, 0.0, 0.0), station=2.0,
                     objects=[], occupancy=occ, blocking_id=1)
    detour_xy = np.asarray([[w["x"], w["y"]] for w in meta["waypoints"]], dtype=float)
    assert not cells.free(detour_xy, 0.90).all()
    assert cells.free(detour_xy, min(rp.OBSTACLE_RADIUS_M)).all()
    # Critical: Safety validating with min(OBSTACLE_RADIUS_M) accepts the fallback!
    assert rp.checked_path(mask, detour_xy, (2.0, 0.0, 0.0), cells,
                           min(rp.OBSTACLE_RADIUS_M), rp.MASK_RESERVE_M)


# --- 3. Multi-detour & original_station & moving-blocker cancel (Patches 2 & 4) ---

def _load_pid_modules_with_stubs(monkeypatch):
    clock = {"t": 100.0}
    rospy_mod = types.ModuleType("rospy")
    rospy_mod.Time = types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_sec=lambda: clock["t"]))
    rospy_mod.Duration = lambda s: float(s)
    rospy_mod.loginfo = lambda *a, **k: None
    rospy_mod.logwarn = lambda *a, **k: None
    rospy_mod.logwarn_throttle = lambda *a, **k: None
    rospy_mod.logerr = lambda *a, **k: None
    rospy_mod.logerr_throttle = lambda *a, **k: None
    rospy_mod.ROSInitException = RuntimeError

    rospkg_mod = types.ModuleType("rospkg")
    rospkg_mod.RosPack = lambda: types.SimpleNamespace(
        get_path=lambda pkg: str(REPO_ROOT / "src" / pkg)
    )

    stubs = {
        "rospy": rospy_mod,
        "rospkg": rospkg_mod,
        "tf": types.ModuleType("tf"),
        "tf.transformations": types.ModuleType("tf.transformations"),
        "geometry_msgs": types.ModuleType("geometry_msgs"),
        "geometry_msgs.msg": types.ModuleType("geometry_msgs.msg"),
        "nav_msgs": types.ModuleType("nav_msgs"),
        "nav_msgs.msg": types.ModuleType("nav_msgs.msg"),
        "std_msgs": types.ModuleType("std_msgs"),
        "std_msgs.msg": types.ModuleType("std_msgs.msg"),
        "std_srvs": types.ModuleType("std_srvs"),
        "std_srvs.srv": types.ModuleType("std_srvs.srv"),
    }
    stubs["tf"].transformations = stubs["tf.transformations"]
    stubs["geometry_msgs.msg"].PoseWithCovarianceStamped = object
    stubs["nav_msgs.msg"].Odometry = object
    stubs["std_msgs.msg"].String = lambda data="": types.SimpleNamespace(data=data)
    stubs["std_msgs.msg"].Int16MultiArray = object
    stubs["std_srvs.srv"].Trigger = object

    for name, mod in stubs.items():
        monkeypatch.setitem(sys.modules, name, mod)

    spec_p = importlib.util.spec_from_file_location(
        "pid_astar_planner_under_test", PID_SCRIPTS / "pid_astar_planner.py"
    )
    planner_mod = importlib.util.module_from_spec(spec_p)
    spec_p.loader.exec_module(planner_mod)

    spec_s = importlib.util.spec_from_file_location(
        "pid_safety_under_test", PID_SCRIPTS / "pid_safety.py"
    )
    safety_mod = importlib.util.module_from_spec(spec_s)
    spec_s.loader.exec_module(safety_mod)
    return planner_mod, safety_mod, clock


def test_resolve_original_station_after_first_detour(monkeypatch):
    planner_mod, _, _ = _load_pid_modules_with_stubs(monkeypatch)
    original = _make_straight_route(length=250.0, step=1.0)

    # Chair is at x=195, y=0.8 (laterally offset from original by 0.8 m on detour #1,
    # where detour #1's local station is only 15.0 m).
    s = planner_mod.resolve_original_station(original, (195.0, 0.8, 0.0), hint_station=None)
    assert s == pytest.approx(195.0, abs=1e-6)

    s_hint = planner_mod.resolve_original_station(original, (195.0, 0.8, 0.0), hint_station=194.2)
    assert s_hint == pytest.approx(195.0, abs=1e-6)


def test_safety_allows_second_detour_with_cooldown_and_original_station(monkeypatch):
    _, safety_mod, clock = _load_pid_modules_with_stubs(monkeypatch)

    orig_route = _make_straight_route(length=250.0, step=1.0)
    # Build a synthetic detour #1 starting at x=180.0 (so its station=0 is x=180)
    detour1_wps = [{"x": float(x), "y": 0.0, "z": 0.0, "yaw_deg": 0.0}
                   for x in np.arange(180.0, 250.1, 1.0)]
    detour1_route = Route({
        "route_key": "A_to_D5", "frame": "map", "reference_point": "chair_centre",
        "body_frame_profile": "builtin", "chair_centre_in_body_xyz": [0.0, 0.0, 0.0],
        "count": len(detour1_wps), "waypoints": detour1_wps,
    })

    s = object.__new__(safety_mod.Safety)
    s.lock = threading.RLock()
    s.route_name = "A_to_D5"
    s.enable_replan = True
    s.enable_receding = False
    s.test_clear = False
    s.route = orig_route
    s.original_route = orig_route
    s.bump_stations = ()
    s.mask = types.SimpleNamespace(clearance_at=lambda _xy: 2.0)
    s.station = 180.0
    s.original_station = 180.0
    s.route_version = "original"
    s.controller_ever_running = True
    s.wheel_pair = (0.0, 0.0)
    s.wheel_at = clock["t"]
    s.static_votes = sw.StaticVoteWindow()
    s.receding_tracks = safety_mod.RecedingTracks()
    s.replan_mode = "COMMITTING"
    s.replan_id = "detour1"
    s.replan_candidate = detour1_route
    s.replan_obstacle_id = 2715
    s.replan_pose = (180.0, 0.0, 0.0)
    s.replan_started = clock["t"]
    s.replan_stage_sent_at = None
    s.replan_error = None
    s.replan_clear_since = None
    s.replan_occupancy = None
    s.replan_last_committed_at = None
    s.replan_count = 0
    s.predicted_cte = None
    s.predicted_pose = None
    s.predicted_at = None
    requests = []
    s.request_pub = types.SimpleNamespace(publish=lambda m: requests.append(json.loads(m.data)))
    s.stage_pub = types.SimpleNamespace(publish=lambda m: None)
    s.commit_pub = types.SimpleNamespace(publish=lambda m: None)
    s.applied_pub = types.SimpleNamespace(publish=lambda m: None)

    # 1) Commit detour #1 -> resets replan_mode to IDLE and starts 5 s cooldown
    ack_msg = types.SimpleNamespace(data=json.dumps({
        "route": "A_to_D5", "plan_id": "detour1", "ok": True,
        "phase": "APPLIED", "route_version": "detour1",
    }))
    s.on_replan_ack(ack_msg)
    assert s.route_version == "detour1"
    assert s.replan_mode == "IDLE"
    assert s.replan_count == 1
    assert s.replan_cooldown_active(clock["t"]) is True

    # 2) Chair drives 15 m along detour #1 to x=195 (station=15, original_station=195)
    #    Encounter obstacle 2844 at 3.8 m ahead (x_local=4.32 -> gap=3.8 m)
    s.station = 15.0
    s.original_station = 195.0

    def make_objs(stamp, motion="static"):
        return {
            "status": "OK", "frame": "chair_centre", "stamp": stamp,
            "objects": [{
                "id": 2844, "motion": motion, "band_relation": "inside",
                "x": 4.32, "y": 0.0, "size": [0.4, 0.4],
                "profile": {"bin_m": 0.2, "y0": -0.2, "min_x": [4.32, 4.32]},
            }],
        }

    # During cooldown (t=104.0..104.8): 5 static frames confirm static_votes,
    # yet must NOT trigger STATIC_REPLAN_EARLY deadlock while cooldown is active!
    for k in range(5):
        clock["t"] = 104.0 + k * 0.2
        s.wheel_at = clock["t"]
        objs = make_objs(clock["t"], "static")
        state, cap, reason, info = s.decide(
            clock["t"], (195.0, 0.0, 0.0), None, None, objs, clock["t"])
    assert s.station == pytest.approx(15.0)
    assert s.original_station == pytest.approx(195.0)
    assert info["static_candidate_id"] == 2844
    assert reason != "STATIC_REPLAN_EARLY"  # No deadlock during cooldown!

    # 3) After 5.0 s cooldown expires (t=105.0): triggers STATIC_REPLAN_EARLY and
    #    requests detour #2 with original_station=195.0 (NOT 15.0)!
    clock["t"] = 105.0
    s.wheel_at = clock["t"]
    objs = make_objs(clock["t"], "static")
    state, cap, reason, info = s.decide(
        clock["t"], (195.0, 0.0, 0.0), None, None, objs, clock["t"])
    assert state == "STOP" and reason == "STATIC_REPLAN_EARLY"
    s.update_replan(clock["t"], state, reason, (195.0, 0.0, 0.0), info, objs)
    assert s.replan_mode == "PLANNING"
    assert len(requests) == 1
    assert requests[0]["blocker_id"] == 2844
    assert requests[0]["station"] == pytest.approx(15.0)
    assert requests[0]["original_station"] == pytest.approx(195.0)

    # 4) If obstacle 2844 starts moving while PLANNING -> immediately cancels replan!
    clock["t"] = 105.2
    moving_objs = make_objs(clock["t"], "moving")
    state, cap, reason, info = s.decide(
        clock["t"], (195.0, 0.0, 0.0), None, None, moving_objs, clock["t"])
    assert state == "CLEAR"
    s.update_replan(clock["t"], state, reason, (195.0, 0.0, 0.0), info, moving_objs)
    assert s.replan_mode == "IDLE"


def test_ffpd_deadzones_and_unclamped_yaw_damping():
    import ff_pid_core as core

    assert core.CTE_DEADZONE_M == pytest.approx(0.01)
    assert core.YAW_DEADZONE_DEG == pytest.approx(1.0)

    route = _make_straight_route(length=30.0, step=0.5)
    ctrl = core.FFPD(route)

    # Small heading error (5 deg -> 4 deg after 1 deg deadzone)
    res_small = ctrl.step(
        pose=(5.0, 0.0, math.radians(5.0)), measured=(0.80, 0.0),
        now=10.0, dt=0.02, motion_policy="CLEAR", speed_limit_mps=0.80,
    )
    assert res_small["yaw"] == pytest.approx(-math.radians(4.0), abs=1e-4)

    # Large heading error (-20 deg -> +19 deg braking): must NOT be clamped at 0.12
    # so yaw damping can still overpower P-term and prevent centerline overshoot.
    ctrl.reset()
    res_shock = ctrl.step(
        pose=(5.0, 0.0, math.radians(-20.0)), measured=(0.80, 0.0),
        now=10.0, dt=0.02, motion_policy="CLEAR", speed_limit_mps=0.80,
    )
    assert res_shock["yaw"] == pytest.approx(math.radians(19.0), abs=1e-4)
