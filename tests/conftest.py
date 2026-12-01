"""Test set-up: the package is imported first so that it can choose an offscreen OpenGL backend before MuJoCo is imported."""

import pytest

import robo_arm_mjcf  # noqa: F401

@pytest.fixture(scope = "session")
def rendering():
    """Skips a test when MuJoCo cannot render offscreen on this machine."""
    mujoco = pytest.importorskip("mujoco")
    from robo_arm_mjcf import perception as PC, scenario as SCN, scene as SC
    try:
        PC.render_rgb(SC.build_scene(SCN.make_scenario(0, "S0"), True), mujoco.MjData(SC.build_scene(SCN.make_scenario(0, "S0"), True)))
    except Exception as e:  # noqa: BLE001
        pytest.skip(f"offscreen rendering is not available: {e}")