"""The estimator of the cube and obstacle poses."""

import math

import numpy as np
import pytest

from robo_arm_mjcf import camera as C
from robo_arm_mjcf import perception as PC
from robo_arm_mjcf import scenario as SCN
from robo_arm_mjcf import scene as SC
from robo_arm_mjcf.mjcf_build import STOW_DEG

CAM = C.Camera.overhead()

# ------------------------------------------------------------------------------------------------ pieces without rendering

def test_colour_masks_separate_the_marked_objects():
    img = np.zeros((4, 6, 3), np.uint8)
    img[...] = (205, 195, 170)                              # table, also the whole last row
    img[0, 0] = (217, 30, 25)                               # cube, lit
    img[0, 1] = (86, 12, 10)                                # cube, side face
    img[1, 0] = (25, 64, 217)                               # obstacle
    img[1, 1] = (10, 20, 80)                                # obstacle, side face
    img[2, 0] = (89, 140, 191)                              # the blue turret: pale, not marked
    img[2, 1] = (230, 115, 115)                             # the pink forearm: pale, not marked
    cube, obst = PC.colour_masks(img)
    assert cube[0, 0] and cube[0, 1] and not cube[1, :2].any() and not cube[2, :2].any()
    assert obst[1, 0] and obst[1, 1] and not obst[0, :2].any() and not obst[2, :2].any()
    assert not cube[3].any() and not obst[3].any()           # the table is neither

def test_blobs_sorted_and_small_ones_dropped():
    m = np.zeros((40, 60), bool)
    m[5:15, 5:15] = True                                    # 100 px
    m[20:35, 30:50] = True                                  # 300 px
    m[2, 55] = True                                         # a speck
    out = PC.blobs(m, min_px = 50)
    assert [len(b) for b in out] == [300, 100]
    assert set(map(tuple, out[1])) == {(u, v) for u in range(5, 15) for v in range(5, 15)}

def test_blobs_are_eight_connected():
    m = np.zeros((10, 10), bool)
    m[np.arange(10), np.arange(10)] = True
    assert len(PC.blobs(m, min_px = 1)) == 1

def test_convex_hull_and_soft_coverage():
    pts = np.array([(0, 0), (10, 0), (10, 10), (0, 10), (5, 5), (3, 7)], float)
    h = PC.convex_hull(pts)
    assert len(h) == 4
    pu, pv = np.meshgrid(np.arange(-5, 16) + 0.5, np.arange(-5, 16) + 0.5)
    cov = PC.soft_coverage(h, pu, pv)
    assert cov.sum() == pytest.approx(100.0, abs = 0.5)                        # area of the square
    assert cov[(pu > 2) & (pu < 8) & (pv > 2) & (pv < 8)].min() == 1.0
    assert cov[(pu < -1) | (pu > 11)].max() == 0.0

def test_nelder_mead_finds_a_minimum():
    f = lambda p: (p[0] - 3.0) ** 2 + 4.0 * (p[1] + 1.0) ** 2 + 0.5
    x, fx = PC.nelder_mead(f, [0.0, 0.0], [1.0, 1.0], 300)
    assert np.allclose(x, [3.0, -1.0], atol = 1e-3) and fx == pytest.approx(0.5, abs = 1e-6)

def test_noise_statistics_and_identity():
    img = np.full((100, 100, 3), 128, np.uint8)
    assert PC.add_noise(img, 0.0, np.random.default_rng(0)) is img
    noisy = PC.add_noise(img, 6.0, np.random.default_rng(0)).astype(float)
    assert noisy.std() == pytest.approx(6.0, rel = 0.05) and noisy.mean() == pytest.approx(128.0, abs = 0.3)
    bright = PC.add_noise(np.full((50, 50, 3), 254, np.uint8), 6.0, np.random.default_rng(1))
    assert bright.max() == 255                                              # clipped, no wrap-around
    assert PC.add_noise(img, 3.0, np.random.default_rng(7)).tolist() == PC.add_noise(img, 3.0, np.random.default_rng(7)).tolist()

def test_yaw_error_wraps_at_ninety_degrees():
    assert PC.yaw_error_deg(math.radians(1.0), math.radians(89.0)) == pytest.approx(2.0)
    assert PC.yaw_error_deg(math.radians(89.0), math.radians(1.0)) == pytest.approx(-2.0)
    assert PC.yaw_error_deg(0.3, 0.3) == pytest.approx(0.0)

def test_match_obstacles_pairs_by_total_distance():
    errs, miss = PC.match_obstacles([(0, 0), (100, 0)], [(101, 0), (0, 1)])
    assert sorted(round(e, 6) for e in errs) == [1.0, 1.0] and miss == 0
    errs, miss = PC.match_obstacles([(0, 0)], [(3, 4), (100, 100)])
    assert errs == [5.0] and miss == 1
    assert PC.match_obstacles([], [(1, 1)]) == ([], 1)

def _blob_from_model(hull, cam = CAM):
    pu, pv = np.meshgrid(np.arange(cam.width) + 0.5, np.arange(cam.height) + 0.5)
    m = PC.soft_coverage(hull, pu, pv) >= 0.5
    return np.argwhere(m)[:, ::-1]                                           # (u, v)

@pytest.mark.parametrize("x,y,yaw_deg", [(150.0, -90.0, 10.0), (120.0, -125.0, 77.0), (185.0, -55.0, 44.0), (150.0, 90.0, 0.0)])
def test_fit_cube_recovers_a_synthetic_silhouette(x, y, yaw_deg):
    pix = _blob_from_model(PC.cube_hull(CAM, x, y, math.radians(yaw_deg)))
    ex, ey, eyaw, cost = PC.fit_cube(CAM, pix)
    assert math.hypot(ex - x, ey - y) < 0.4
    assert abs(PC.yaw_error_deg(eyaw, math.radians(yaw_deg))) < 0.8 and cost < 0.05

def test_fit_cylinders_one_and_two_overlapping():
    pix = _blob_from_model(PC.cylinder_hull(CAM, 140.0, -20.0))
    pos, cost = PC.fit_cylinders(CAM, pix, [(143.0, -17.0)])
    assert math.dist(pos[0], (140.0, -20.0)) < 0.3 and cost < 0.05
    a, b = (110.0, 10.0), (130.0, 30.0)                                       # 28 mm apart: their silhouettes merge
    both = np.vstack([_blob_from_model(PC.cylinder_hull(CAM, *a)), _blob_from_model(PC.cylinder_hull(CAM, *b))])
    both = np.unique(both, axis = 0)
    pos, cost = PC.fit_cylinders(CAM, both, [(112.0, 12.0), (128.0, 28.0)])
    errs, miss = PC.match_obstacles([tuple(p) for p in pos], [a, b])
    assert max(errs) < 0.5 and miss == 0

def test_perceive_image_on_a_synthetic_image_with_a_calibration_error():
    """Rendered by the estimator's own model with a rotated camera: the estimate is then wrong by exactly the calibration error."""
    img = np.zeros((CAM.height, CAM.width, 3), np.uint8)
    img[...] = (205, 195, 170)
    pu, pv = np.meshgrid(np.arange(CAM.width) + 0.5, np.arange(CAM.height) + 0.5)
    img[PC.soft_coverage(PC.cube_hull(CAM, 150.0, -90.0, 0.4), pu, pv) >= 0.5] = (217, 30, 25)
    img[PC.soft_coverage(PC.cylinder_hull(CAM, 150.0, 20.0), pu, pv) >= 0.5] = (25, 64, 217)
    est = PC.perceive_image(img, CAM)
    assert est.ok and math.hypot(est.cube_xy[0] - 150.0, est.cube_xy[1] + 90.0) < 0.4
    assert abs(PC.yaw_error_deg(est.cube_yaw, 0.4)) < 0.8 and len(est.obstacles) == 1 and math.dist(est.obstacles[0], (150.0, 20.0)) < 0.4
    wrong = PC.perceive_image(img, CAM.perturbed(C.CameraError((3.0, 0, 0), (0, 0, 0))))
    assert math.dist(wrong.cube_xy, (150.0, -90.0)) == pytest.approx(3.0, abs = 0.5)

def test_no_cube_is_reported_not_guessed():
    img = np.zeros((CAM.height, CAM.width, 3), np.uint8)
    img[...] = (205, 195, 170)
    est = PC.perceive_image(img, CAM)
    assert not est.ok and "no cube" in est.reason and est.cube_xy is None

def test_a_red_object_outside_the_work_area_is_ignored():
    img = np.zeros((CAM.height, CAM.width, 3), np.uint8)
    img[...] = (205, 195, 170)
    img[440:470, 20:60] = (217, 30, 25)
    assert not PC.perceive_image(img, CAM).ok

# ------------------------------------------------------------------------------------------------------- with rendering

def _stow_scene(seed = 0, family = "S2"):
    import mujoco
    sc = SCN.make_scenario(seed, family)
    model = SC.build_scene(sc, True)
    data = mujoco.MjData(model)
    data.qpos[:5] = np.radians(STOW_DEG[:5])
    mujoco.mj_forward(model, data)
    return sc, model, data

@pytest.mark.parametrize("family,seed", [("S1", 2), ("S2", 0), ("S2", 7)])
def test_nominal_estimate_is_sub_millimetre(rendering, family, seed):
    sc, model, data = _stow_scene(seed, family)
    est = PC.perceive(model, data, np.random.default_rng(0))
    assert est.ok and est.n_blobs[0] == 1
    assert math.dist(est.cube_xy, sc.pick_xy) < 1.0 and abs(PC.yaw_error_deg(est.cube_yaw, sc.yaw)) < 2.0
    errs, miss = PC.match_obstacles(est.obstacles, sc.obstacles)
    assert miss == 0 and all(e < 1.0 for e in errs) and len(est.obstacles) == len(sc.obstacles)

def test_image_noise_up_to_the_protocol_maximum_does_not_matter(rendering):
    sc, model, data = _stow_scene(3, "S2")
    base = PC.perceive(model, data, np.random.default_rng(0), 0.0)
    noisy = PC.perceive(model, data, np.random.default_rng(0), 12.0)
    assert math.dist(base.cube_xy, noisy.cube_xy) < 0.5

def test_a_tilted_calibration_moves_the_estimate_by_the_tilt(rendering):
    sc, model, data = _stow_scene(1, "S1")
    err = C.CameraError((0, 0, 0), (math.radians(1.0), 0, 0))
    est = PC.perceive(model, data, np.random.default_rng(0), 2.0, err)
    assert 6.0 < math.dist(est.cube_xy, sc.pick_xy) < 9.0                    # about 450 mm x tan(1 degree)

def test_the_stow_pose_keeps_the_arm_out_of_the_view_of_the_work_area(rendering):
    """No arm pixel in the image of the work area (up to the obstacle height) in the stow pose, in any scenario of S2."""
    import mujoco
    arm = {"turret", "upper_arm", "forearm", "wrist", "gripper", "finger_a", "finger_b"}
    for seed in (0, 1, 2):
        sc, model, data = _stow_scene(seed, "S2")
        r = mujoco.Renderer(model, SC.CAMERA_SIZE[1], SC.CAMERA_SIZE[0])
        r.enable_segmentation_rendering()
        r.update_scene(data, camera = SC.CAMERA_NAME)
        seg = r.render()[..., 0]
        try:
            r.close()
        except Exception:  # noqa: BLE001
            r._gl_context = None
        u0, u1, v0, v1 = PC.roi_box(CAM)
        ids = np.unique(seg[v0:v1, u0:u1])
        assert not any(i >= 0 and model.body(model.geom_bodyid[i]).name in arm for i in ids)

def test_perceive_is_deterministic(rendering):
    sc, model, data = _stow_scene(4, "S2")
    a = PC.perceive(model, data, np.random.default_rng(3), 2.0)
    b = PC.perceive(model, data, np.random.default_rng(3), 2.0)
    assert a.cube_xy == b.cube_xy and a.obstacles == b.obstacles