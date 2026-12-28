"""scripts/render_episodes.py records an episode without changing it and encodes it."""

import importlib.util
import shutil
import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("mujoco")
ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("render_episodes", ROOT / "scripts" / "render_episodes.py")
RE = importlib.util.module_from_spec(spec)
sys.modules["render_episodes"] = RE
spec.loader.exec_module(RE)

def test_clips_name_the_outcomes_the_tables_count():
    assert [c.name for c in RE.CLIPS] == ["episode_success", "episode_grasp_failure", "episode_collision"]
    assert [c.k for c in RE.CLIPS] == [0.0, 2.0, 2.0] and all(c.seed < 1000 for c in RE.CLIPS)       # development seeds only

def test_caption_keeps_the_shape_and_changes_pixels():
    img = np.full((120, 160, 3), 200, np.uint8)
    out = RE.caption(img, ["a", "b"], ["c"])
    assert out.shape == img.shape and out.dtype == np.uint8 and not np.array_equal(out, img)

@pytest.mark.skipif(shutil.which("ffmpeg") is None, reason = "ffmpeg not installed")
def test_encode_writes_a_gif_and_an_mp4(tmp_path):
    frames = [np.full((36, 48, 3), 40 * i, np.uint8) for i in range(6)]
    for name in ("x.gif", "x.mp4"):
        RE.encode(frames, tmp_path / name, fps = 6)
        assert (tmp_path / name).stat().st_size > 100

def test_recording_does_not_change_the_episode_and_restores_the_monitor():
    from robo_arm_mjcf import episode as EP
    original = EP.Monitor
    clip = RE.CLIPS[0]
    frames, res = RE.record(clip)
    assert EP.Monitor is original
    assert res.success and len(frames) > 100 and frames[0][1].shape == (RE.HEIGHT, RE.WIDTH, 3)
    ts = [t for t, _ in frames]
    assert ts == sorted(ts) and ts[1] - ts[0] == pytest.approx(1.0 / RE.FPS, abs = 0.003)
    # the same episode run without the recorder has the same outcome and the same final-state hash
    import mujoco
    from robo_arm_mjcf import arm_parameters as AP, ik as IK, system as SY, trajectory as T
    par = AP.read(RE.PARAMS)
    model = mujoco.MjModel.from_xml_path(str(RE.XML))
    plain = SY.run_system_episode(clip.seed, clip.family, par, IK.ArmKinematics(par), T.limits_from_model(model, par),
                                  np.append(model.key_qpos[2][:5], 0.0), par["finger_travel"] * 1e-3, k = clip.k)
    assert plain.success and plain.outcome.state_hash == res.outcome.state_hash