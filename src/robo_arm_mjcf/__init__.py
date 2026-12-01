"""robo_arm_mjcf: analysis and simulation code for a 3D-printable hobby-servo arm."""

import os as _os
import sys as _sys

# Headless rendering for the perception. On Linux without a display, MuJoCo needs an offscreen context: use EGL with the
# software rasteriser. A user's own MUJOCO_GL is never overridden, and macOS is left alone.

if _sys.platform.startswith("linux") and not _os.environ.get("DISPLAY") and "MUJOCO_GL" not in _os.environ:
    _os.environ["MUJOCO_GL"] = "egl"
    _os.environ.setdefault("EGL_PLATFORM", "surfaceless")
    _os.environ.setdefault("PYOPENGL_PLATFORM", "egl")
    _os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")

__all__ = ["servos", "kinematics", "statics", "gripper", "study"]