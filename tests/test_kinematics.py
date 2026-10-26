import numpy as np
import pytest

from robo_arm_mjcf.kinematics import fk_planar, ik_planar, task_points, to_polar, span_deg, AREA_SIZE

L1, L2, L3, Z0 = 130.0, 130.0, 100.0, 90.0

def test_fk_straight_arm_reaches_sum_of_lengths():
    out = fk_planar(0.0, 0.0, 0.0, L1, L2, L3, Z0)
    assert out["tcp"][0] == pytest.approx(L1 + L2 + L3)
    assert out["tcp"][1] == pytest.approx(Z0)

def test_fk_known_pose():
    # th2 = 90 deg (up), th3 = -90 deg (forearm horizontal forward), th4 = -90 deg (tool down)
    out = fk_planar(np.pi / 2, -np.pi / 2, -np.pi / 2, L1, L2, L3, Z0)
    assert out["elbow"] == pytest.approx([0.0, Z0 + L1], abs = 1e-9)
    assert out["wrist"] == pytest.approx([L2, Z0 + L1], abs = 1e-9)
    assert out["tcp"] == pytest.approx([L2, Z0 + L1 - L3], abs = 1e-9)
    assert out["phi"] == pytest.approx(-np.pi / 2)

def test_ik_fk_round_trip_over_random_targets():
    rng = np.random.default_rng(1)
    r = rng.uniform(150, 255, 500)
    z = rng.uniform(15, 100, 500)
    phi = np.full(500, -np.pi / 2)
    th2, th3, th4, ok = ik_planar(r, z, phi, L1, L2, L3, Z0)
    # Some random targets are genuinely out of reach: confirm that independently of ik_planar.
    wrist_dist = np.hypot(r - L3 * np.cos(phi), (z - L3 * np.sin(phi)) - Z0)
    assert (ok == (wrist_dist <= L1 + L2 + 1e-9)).all()
    assert ok.sum() > 300 and (~ok).sum() > 0  # the test exercises both cases
    assert np.isnan(th2[~ok]).all()
    tcp = fk_planar(th2[ok], th3[ok], th4[ok], L1, L2, L3, Z0)["tcp"]
    assert tcp[:, 0] == pytest.approx(r[ok], abs = 1e-8)
    assert tcp[:, 1] == pytest.approx(z[ok], abs = 1e-8)
    assert (th3[ok] <= 0).all()  # elbow-up convention

def test_ik_unreachable_returns_nan():
    th2, th3, th4, ok = ik_planar(1000.0, 15.0, -np.pi / 2, L1, L2, L3, Z0)
    assert not ok
    assert np.isnan(th2) and np.isnan(th3) and np.isnan(th4)

def test_ik_target_at_maximum_reach_is_ok():
    # Wrist point at exactly L1 + L2 from the shoulder, in the horizontal plane through the shoulder.
    th2, th3, th4, ok = ik_planar(L1 + L2, Z0 - L3, -np.pi / 2, L1, L2, L3, Z0)
    assert ok and th3 == pytest.approx(0.0, abs = 1e-6)

def test_task_points_deterministic_and_inside_areas():
    # Default areas are the REQUIREMENTS v0.3 ones: 80 mm squares centred at x = 150 mm, y = -90 and +90 mm.
    a = task_points(1000, seed = 3)
    b = task_points(1000, seed = 3)
    assert np.array_equal(a, b)
    assert a.shape == (1000 + 50, 2)  # two 5x5 corner grids appended
    half = AREA_SIZE / 2
    assert (a[:, 0] >= 150 - half - 1e-9).all() and (a[:, 0] <= 150 + half + 1e-9).all()
    assert (np.abs(a[:, 1]) >= 90 - half - 1e-9).all() and (np.abs(a[:, 1]) <= 90 + half + 1e-9).all()

def test_task_points_contain_extreme_corners():
    pts = task_points(10, seed = 0)
    r, yaw = to_polar(pts)
    assert r.max() == pytest.approx(np.hypot(190, 130))   # 230.2 mm, the figure quoted in REQUIREMENTS section 3
    assert r.min() == pytest.approx(np.hypot(110, 50))    # 120.8 mm

def test_task_points_old_areas_still_available_by_argument():
    r, _ = to_polar(task_points(10, seed = 0, x_centre = 180.0))
    assert r.max() == pytest.approx(np.hypot(220, 130))

def test_span_deg_ignores_nan():
    assert span_deg(np.array([np.nan, 0.0, np.pi / 2])) == pytest.approx(90.0)
    assert span_deg(np.array([np.nan])) == 0.0