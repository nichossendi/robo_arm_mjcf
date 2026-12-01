"""The pinhole model of the overhead camera and the calibration residual."""

import math

import numpy as np
import pytest

from robo_arm_mjcf import camera as C
from robo_arm_mjcf import scene as SC

@pytest.fixture(scope = "module")
def cam():
    return C.Camera.overhead()

def test_axes_are_orthonormal_and_look_down(cam):
    assert np.allclose(cam.R.T @ cam.R, np.eye(3), atol = 1e-12)
    assert np.allclose(cam.R[:, 2], [0, 0, 1])            # the camera looks along its own -z, which is world down

def test_image_orientation(cam):
    u0, v0 = cam.project(np.array([150.0, 0.0, 0.0]))
    assert (u0, v0) == pytest.approx((SC.CAMERA_SIZE[0] / 2, SC.CAMERA_SIZE[1] / 2))
    assert cam.project(np.array([200.0, 0.0, 0.0]))[1] < v0            # image up is world +x
    assert cam.project(np.array([150.0, -50.0, 0.0]))[0] > u0          # image right is world -y

def test_ray_to_plane_inverts_project(cam):
    rng = np.random.default_rng(0)
    for z in (0.0, 30.0, 100.0):
        p = np.column_stack([rng.uniform(80, 220, 20), rng.uniform(-160, 160, 20), np.full(20, z)])
        assert np.allclose(cam.ray_to_plane(cam.project(p), z), p, atol = 1e-9)

def test_taller_points_appear_further_from_the_centre(cam):
    lo = cam.project(np.array([150.0, -100.0, 0.0]))
    hi = cam.project(np.array([150.0, -100.0, 100.0]))
    assert abs(hi[0] - SC.CAMERA_SIZE[0] / 2) > abs(lo[0] - SC.CAMERA_SIZE[0] / 2)

def test_zero_error_changes_nothing(cam):
    assert cam.perturbed(None) is cam and cam.perturbed(C.CameraError()) is cam

def test_translation_error_shifts_the_estimate_by_the_same_amount(cam):
    est = cam.perturbed(C.CameraError((3.0, 0.0, 0.0), (0, 0, 0)))
    uv = cam.project(np.array([160.0, 40.0, 30.0]))
    got = est.ray_to_plane(uv, 30.0)
    assert np.allclose(got - [160.0, 40.0, 30.0], [3.0, 0.0, 0.0], atol = 1e-9)

def test_one_degree_of_tilt_is_about_eight_millimetres_at_the_table(cam):
    est = cam.perturbed(C.CameraError((0, 0, 0), (math.radians(1.0), 0, 0)))
    centre = est.ray_to_plane(cam.project(np.array([150.0, 0.0, 0.0])), 0.0)
    assert math.dist(centre[:2], [150.0, 0.0]) == pytest.approx(SC.CAMERA_POS_MM[2] * math.tan(math.radians(1.0)), rel = 0.01)

def test_rodrigues_is_a_rotation():
    R = C.rodrigues(np.array([0.1, -0.2, 0.3]))
    assert np.allclose(R @ R.T, np.eye(3), atol = 1e-12) and np.linalg.det(R) == pytest.approx(1.0)
    assert np.allclose(C.rodrigues(np.zeros(3)), np.eye(3))

def test_draw_camera_error_ranges_and_determinism():
    assert C.draw_camera_error(np.random.default_rng(1), 0.0).is_zero
    for k in (1.0, 2.0):
        errs = [C.draw_camera_error(np.random.default_rng(s), k) for s in range(300)]
        t = [np.linalg.norm(e.translation_mm) for e in errs]
        r = [math.degrees(np.linalg.norm(e.rotation_vec_rad)) for e in errs]
        assert max(t) <= 3.0 * k + 1e-9 and max(r) <= 1.0 * k + 1e-9
        assert max(t) > 0.9 * 3.0 * k and max(r) > 0.9 * k and min(t) < 0.3 * k
    assert C.draw_camera_error(np.random.default_rng(5), 1.0) == C.draw_camera_error(np.random.default_rng(5), 1.0)

def test_projection_agrees_with_the_mujoco_render(rendering):
    """The estimator's pinhole model is the renderer's: the cube's projected corners bound its segmentation mask."""
    import mujoco
    from robo_arm_mjcf import scenario as SCN
    sc = SCN.make_scenario(1, "S1")
    model = SC.build_scene(sc, True)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    r = mujoco.Renderer(model, SC.CAMERA_SIZE[1], SC.CAMERA_SIZE[0])
    r.enable_segmentation_rendering()
    r.update_scene(data, camera = SC.CAMERA_NAME)
    seg = r.render()[..., 0]
    try:
        r.close()
    except Exception:  # noqa: BLE001
        r._gl_context = None
    ys, xs = np.nonzero(seg == model.geom("cube").id)
    x, y = sc.pick_xy
    c, s = math.cos(sc.yaw), math.sin(sc.yaw)
    pts = np.array([(x + c * a - s * b, y + s * a + c * b, z) for a in (-15, 15) for b in (-15, 15) for z in (0, 30)])
    uv = C.Camera.overhead().project(pts)
    assert abs(xs.min() - uv[:, 0].min()) < 1.0 and abs(xs.max() + 1 - uv[:, 0].max()) < 1.5
    assert abs(ys.min() - uv[:, 1].min()) < 1.0 and abs(ys.max() + 1 - uv[:, 1].max()) < 1.5