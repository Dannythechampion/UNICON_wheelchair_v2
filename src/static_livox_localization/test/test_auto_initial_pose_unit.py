import importlib.util
import json
import math
from pathlib import Path
import sys

import numpy as np
import pytest


ROOT = Path(__file__).parents[1]
MODULE_PATH = ROOT / "scripts" / "initial_pose_candidates.py"
GLOBAL_MODULE_PATH = ROOT / "scripts" / "initial_pose_global_search.py"


def load_module():
    assert MODULE_PATH.exists(), "known-start candidate module is not implemented"
    spec = importlib.util.spec_from_file_location(
        "initial_pose_candidates_under_test", MODULE_PATH
    )
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def load_global_module():
    assert GLOBAL_MODULE_PATH.exists(), "global fallback module is not implemented"
    spec = importlib.util.spec_from_file_location(
        "initial_pose_global_search_under_test", GLOBAL_MODULE_PATH
    )
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    sys.path.insert(0, str(ROOT / "scripts"))
    try:
        spec.loader.exec_module(module)
    finally:
        sys.path.pop(0)
    return module


def write_route(path, **overrides):
    document = {
        "frame": "map",
        "body_frame_profile": "builtin",
        "count": 1,
        "waypoints": [
            {"x": 5.15, "y": 1.13, "z": -0.12, "yaw_deg": 14.2},
        ],
    }
    document.update(overrides)
    path.write_text(json.dumps(document), encoding="utf-8")
    return path


def test_known_start_route_parses_first_waypoint_as_an_unscored_prior(tmp_path):
    module = load_module()
    route = write_route(tmp_path / "route.json")

    candidate = module.load_known_start(route, "map", "builtin")

    assert candidate.source == "known_start_route"
    assert candidate.score is None
    assert candidate.x == pytest.approx(5.15)
    assert candidate.y == pytest.approx(1.13)
    assert candidate.z == pytest.approx(-0.12)
    assert candidate.yaw_rad == pytest.approx(math.radians(14.2))


@pytest.mark.parametrize(
    ("overrides", "reason"),
    [
        ({"waypoints": [], "count": 0}, "empty_waypoints"),
        ({"frame": "camera_init"}, "frame_mismatch"),
        ({"body_frame_profile": "vn100"}, "body_frame_profile_mismatch"),
    ],
)
def test_known_start_route_rejects_unsafe_contracts(tmp_path, overrides, reason):
    module = load_module()
    route = write_route(tmp_path / "route.json", **overrides)

    with pytest.raises(module.KnownStartRouteError) as captured:
        module.load_known_start(route, "map", "builtin")

    assert captured.value.reason == reason


def test_known_start_prior_bypasses_coarse_score_while_global_fallback_does_not(
    tmp_path,
):
    module = load_module()
    prior = module.load_known_start(
        write_route(tmp_path / "route.json"), "map", "builtin"
    )
    low = module.InitializationCandidate(
        x=100.0,
        y=200.0,
        z=0.0,
        yaw_rad=0.0,
        score=0.10,
        source="global_search",
    )
    accepted = module.InitializationCandidate(
        x=101.0,
        y=201.0,
        z=0.0,
        yaw_rad=0.1,
        score=0.30,
        source="global_search",
    )

    attempts = module.initialization_attempts(prior, (low, accepted), 0.25, 4)

    assert attempts == (prior, accepted)


def test_global_fallback_rejects_nonbinary_pcd_with_typed_error(tmp_path):
    module = load_global_module()
    invalid = tmp_path / "invalid.pcd"
    invalid.write_bytes(b"not a point cloud")

    with pytest.raises(module.BinaryPcdError) as captured:
        module.load_pcd_xyz(invalid)

    assert captured.value.reason == "unsupported_header"


def write_binary_pcd(path, points, trailing=b""):
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z intensity\n"
        "SIZE 4 4 4 4\n"
        "TYPE F F F F\n"
        "COUNT 1 1 1 1\n"
        "WIDTH {n}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        "POINTS {n}\n"
        "DATA binary\n"
    ).format(n=len(points))
    body = np.asarray(points, dtype=np.float32).tobytes()
    path.write_bytes(header.encode("ascii") + body + trailing)
    return path


def test_global_fallback_ignores_trailing_zero_padding(tmp_path):
    module = load_global_module()
    points = [(1.0, 2.0, 3.0, 10.0), (-4.0, 5.5, 0.25, 20.0)]
    # route2_intern.pcd carries exactly this much writer padding.
    padded = write_binary_pcd(tmp_path / "padded.pcd", points, b"\0" * 3904)

    loaded = module.load_pcd_xyz(padded)

    assert loaded.tolist() == [[1.0, 2.0, 3.0], [-4.0, 5.5, 0.25]]


@pytest.mark.parametrize(
    "trailing", [b"\0\0\0\x01", None], ids=["nonzero_tail", "short"]
)
def test_global_fallback_still_rejects_a_payload_it_cannot_account_for(
    tmp_path, trailing
):
    module = load_global_module()
    points = [(1.0, 2.0, 3.0, 10.0), (-4.0, 5.5, 0.25, 20.0)]
    path = write_binary_pcd(tmp_path / "bad.pcd", points, trailing or b"")
    if trailing is None:
        path.write_bytes(path.read_bytes()[:-8])

    with pytest.raises(module.BinaryPcdError) as captured:
        module.load_pcd_xyz(path)

    assert captured.value.reason == "payload_size_mismatch"


def test_handshake_rejects_stale_tracking_from_an_older_seed():
    module = load_module()
    stale = {"sequence": 10, "reset_count": 3, "message": "TRACKING"}

    assert not module.seed_was_acknowledged(stale, 10, 3)
    assert not module.seed_was_acknowledged(stale, 9, 3)
    assert not module.tracking_was_verified(stale, 10, 4, True)


def test_handshake_accepts_only_same_generation_after_verifying():
    module = load_module()
    manual = {"sequence": 11, "reset_count": 4, "message": "MANUAL_ALIGN"}
    tracking = {"sequence": 13, "reset_count": 4, "message": "TRACKING"}

    assert module.seed_was_acknowledged(manual, 10, 3)
    assert not module.tracking_was_verified(tracking, 11, 4, False)
    assert module.tracking_was_verified(tracking, 11, 4, True)


def test_stationary_stability_rejects_localization_walk_with_fixed_odometry():
    module = load_module()
    monitor = module.StationaryStabilityMonitor()

    assert monitor.observe((10.0, 4.0, 0.1), (0.0, 0.0, 0.0)) is None
    refusal = monitor.observe((10.3, 4.0, 0.1), (0.004, 0.0, 0.0))

    assert refusal == "LOCALIZATION_MOVED_WHILE_STATIONARY"


def test_stationary_stability_accepts_sensor_noise_inside_both_bounds():
    module = load_module()
    monitor = module.StationaryStabilityMonitor()

    assert monitor.observe((10.0, 4.0, 0.1), (0.0, 0.0, 0.0)) is None
    assert monitor.observe((10.03, 4.02, 0.11), (0.01, 0.0, 0.005)) is None


def test_known_start_rejects_a_route_that_faces_away_from_its_own_path(tmp_path):
    """The 0727 route stored -175 deg where the chair actually faced +4 deg:
    generated from a spin-in-place start, the polyline direction between
    consecutive samples was arbitrary. Seeded as the initialization prior it
    aimed ICP backwards, so verification could never converge and every
    startup fell through to the global search."""
    route = tmp_path / "reversed.json"
    route.write_text(json.dumps({
        "frame": "map",
        "body_frame_profile": "builtin",
        "count": 2,
        "waypoints": [
            {"x": 0.0, "y": 0.0, "z": 0.0, "yaw_deg": -175.4},
            {"x": 4.4, "y": 1.0, "z": 0.0, "yaw_deg": 10.0},
        ],
    }), encoding="utf-8")

    module = load_module()
    with pytest.raises(module.KnownStartRouteError) as raised:
        module.load_known_start(route, "map", "builtin")
    assert "start_heading_reversed" in str(raised.value)


def test_known_start_accepts_a_heading_that_merely_lags_the_first_turn(tmp_path):
    """Facing a little off the first segment is normal - the chair turns as
    it pulls away - so only a reversal is refused."""
    route = tmp_path / "ok.json"
    route.write_text(json.dumps({
        "frame": "map",
        "body_frame_profile": "builtin",
        "count": 2,
        "waypoints": [
            {"x": 0.0, "y": 0.0, "z": 0.0, "yaw_deg": 3.7},
            {"x": 4.4, "y": 1.0, "z": 0.0, "yaw_deg": 10.0},
        ],
    }), encoding="utf-8")

    module = load_module()
    candidate = module.load_known_start(route, "map", "builtin")
    assert abs(math.degrees(candidate.yaw_rad) - 3.7) < 1e-6


def _load_auto_initial_pose_with_fake_clock(monkeypatch):
    import types

    clock = {"t": 100.0}
    on_sleep = {"cb": None}

    rospy_mod = types.ModuleType("rospy")
    rospy_mod.Time = types.SimpleNamespace(now=lambda: clock["t"])
    rospy_mod.Duration = lambda s: float(s)
    rospy_mod.is_shutdown = lambda: False

    def _sleep(dt):
        clock["t"] += float(dt)
        if on_sleep["cb"] is not None:
            on_sleep["cb"](clock["t"])

    rospy_mod.sleep = _sleep
    rospy_mod.logerr = lambda *a, **k: None
    rospy_mod.logwarn = lambda *a, **k: None
    rospy_mod.loginfo = lambda *a, **k: None

    stub_modules = {
        "rospy": rospy_mod,
        "geometry_msgs": types.ModuleType("geometry_msgs"),
        "geometry_msgs.msg": types.ModuleType("geometry_msgs.msg"),
        "diagnostic_msgs": types.ModuleType("diagnostic_msgs"),
        "diagnostic_msgs.msg": types.ModuleType("diagnostic_msgs.msg"),
        "nav_msgs": types.ModuleType("nav_msgs"),
        "nav_msgs.msg": types.ModuleType("nav_msgs.msg"),
        "sensor_msgs": types.ModuleType("sensor_msgs"),
        "sensor_msgs.msg": types.ModuleType("sensor_msgs.msg"),
        "sensor_msgs.point_cloud2": types.ModuleType("sensor_msgs.point_cloud2"),
        "std_srvs": types.ModuleType("std_srvs"),
        "std_srvs.srv": types.ModuleType("std_srvs.srv"),
        "tf": types.ModuleType("tf"),
        "tf.transformations": types.ModuleType("tf.transformations"),
    }
    stub_modules["geometry_msgs.msg"].PoseWithCovarianceStamped = object
    stub_modules["diagnostic_msgs.msg"].DiagnosticArray = object
    stub_modules["nav_msgs.msg"].Odometry = object
    stub_modules["sensor_msgs.msg"].PointCloud2 = object
    stub_modules["std_srvs.srv"].SetBool = object
    stub_modules["tf"].transformations = stub_modules["tf.transformations"]
    stub_modules["sensor_msgs"].point_cloud2 = stub_modules["sensor_msgs.point_cloud2"]

    for name, mod in stub_modules.items():
        monkeypatch.setitem(sys.modules, name, mod)

    script_path = ROOT / "scripts" / "auto_initial_pose.py"
    spec = importlib.util.spec_from_file_location(
        "auto_initial_pose_under_test", script_path
    )
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module, on_sleep


def test_wait_for_stationary_stability_ignores_stale_prereset_pose(monkeypatch):
    """Regression test for the 0.101 s false reject: a stale pre-reset pose
    sitting in state['localization_pose'] when TRACKING arrives must NOT become
    the StationaryStabilityMonitor baseline."""
    module, on_sleep = _load_auto_initial_pose_with_fake_clock(monkeypatch)

    state = {
        "message": "TRACKING",
        "reset_count": 4,
        # Stale pose far from the true converged pose (e.g., from an earlier candidate)
        "localization_pose": (10.0, 20.0, 1.5),
        "odometry_pose": (0.0, 0.0, 0.0),
        "pose_sequence": 50,
        "odom_sequence": 100,
    }

    def feed_converged_pose(_t):
        # 0.1 s after TRACKING, the newly converged pose arrives and stays steady
        state["pose_sequence"] += 1
        state["odom_sequence"] += 1
        state["localization_pose"] = (87.5, -15.2, -0.05)
        state["odometry_pose"] = (0.001, 0.0, 0.0)

    on_sleep["cb"] = feed_converged_pose

    assert module.wait_for_stationary_stability(state, 4, 2.0) is True


def test_wait_for_stationary_stability_still_rejects_post_tracking_drift(monkeypatch):
    """After fresh post-TRACKING poses arrive, genuine drift must still fail."""
    module, on_sleep = _load_auto_initial_pose_with_fake_clock(monkeypatch)

    state = {
        "message": "TRACKING",
        "reset_count": 4,
        "localization_pose": (10.0, 20.0, 1.5),
        "odometry_pose": (0.0, 0.0, 0.0),
        "pose_sequence": 50,
        "odom_sequence": 100,
    }
    ticks = {"n": 0}

    def feed_drifting_pose(_t):
        ticks["n"] += 1
        state["pose_sequence"] += 1
        state["odom_sequence"] += 1
        # Fresh baseline on tick 1, then 0.30 m jump on tick 3 with fixed odom
        x = 87.5 if ticks["n"] < 3 else 87.85
        state["localization_pose"] = (x, -15.2, -0.05)
        state["odometry_pose"] = (0.0, 0.0, 0.0)

    on_sleep["cb"] = feed_drifting_pose

    assert module.wait_for_stationary_stability(state, 4, 2.0) is False


def test_known_site_min_score_thresholds(monkeypatch):
    module, _ = _load_auto_initial_pose_with_fake_clock(monkeypatch)
    assert module.known_site_min_score("known_site:A") == pytest.approx(0.55)
    assert module.known_site_min_score("known_site:D4") == pytest.approx(0.48)
    assert module.known_site_min_score("known_site:D5") == pytest.approx(0.45)
