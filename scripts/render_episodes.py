"""
Render pick-and-place episodes to video (demonstration only, not a result).

    python scripts/render_episodes.py                 # the three clips of docs/media/ (about 2 minutes)
    python scripts/render_episodes.py --seed 3 --family S2 --k 0 --name my_clip

An episode is run exactly as `system.run_system_episode` runs it (same seed, same configuration, same outcome). The only addition is a recording
monitor that renders the physics scene to an image every 1/fps of simulated time. The rendering uses a free camera, not the overhead
camera of the perception and does not change the physics (the video is of the dynamic scene after the plan has been made).
Three clips are made by default: a success at nominal values, a grasp failure at randomisation scale k = 2 and a collision at k = 2.
Each clip gets a caption with the seed, configuration, simulated time and the outcome and failure category the episode logged.
Outputs: one GIF per clip (for the README) and one MP4 with the three clips one after the other, in docs/media/.
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import List

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

import numpy as np  # noqa: E402

import robo_arm_mjcf  # noqa: E402,F401  (sets the headless GL environment before mujoco is imported)

MEDIA = REPO_ROOT / "docs" / "media"
XML = REPO_ROOT / "sim" / "robo_arm.xml"
PARAMS = REPO_ROOT / "cad" / "arm_parameters.csv"
WIDTH, HEIGHT, FPS = 480, 360, 15
CAMERA = dict(lookat = (0.12, 0.0, 0.09), distance = 0.76, azimuth = 138.0, elevation = -48.0)

@dataclass(frozen = True)
class Clip:
    name: str
    seed: int
    family: str
    k: float
    title: str

# Development seeds. The two failing clips are episodes the benchmark tables count as failures (see docs/CALIBRATION_EXPERIMENT.md, the nominal column).
CLIPS = (
    Clip("episode_success", 3, "S2", 0.0, "Nominal assumptions (C0), family S2"),
    Clip("episode_grasp_failure", 0, "S1", 2.0, "All assumptions randomised, k = 2, family S1"),
    Clip("episode_collision", 1, "S2", 2.0, "All assumptions randomised, k = 2, family S2"),
)

def make_recorder(frames: list, fps: int = FPS, size = (HEIGHT, WIDTH), camera = CAMERA):
    """A subclass of episode.Monitor that also renders a frame every 1/fps of simulated time. `frames` collects uint8 arrays."""
    import mujoco
    from robo_arm_mjcf import episode as EP

    class Recorder(EP.Monitor):
        def __init__(self, model):
            super().__init__(model)
            self.renderer = mujoco.Renderer(model, size[0], size[1])
            self.cam = mujoco.MjvCamera()
            self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            self.cam.lookat[:] = camera["lookat"]
            self.cam.distance, self.cam.azimuth, self.cam.elevation = camera["distance"], camera["azimuth"], camera["elevation"]
            self.next = 0.0

        def __call__(self, data):
            super().__call__(data)
            if data.time + 1e-9 >= self.next:
                self.renderer.update_scene(data, camera = self.cam)
                frames.append((float(data.time), self.renderer.render().copy()))
                self.next += 1.0 / fps

    return Recorder

def record(clip: Clip, fps: int = FPS):
    """Run the episode of `clip` with the recording monitor. Returns (frames [(t, image)], SystemResult)."""
    import mujoco
    from robo_arm_mjcf import arm_parameters as AP
    from robo_arm_mjcf import episode as EP
    from robo_arm_mjcf import ik as IK
    from robo_arm_mjcf import system as SY
    from robo_arm_mjcf import trajectory as T

    par = AP.read(PARAMS)
    model = mujoco.MjModel.from_xml_path(str(XML))
    lim = T.limits_from_model(model, par)
    q0 = np.append(model.key_qpos[2][:5], 0.0)
    frames: list = []
    original = EP.Monitor
    EP.Monitor = make_recorder(frames, fps)
    try:
        res = SY.run_system_episode(clip.seed, clip.family, par, IK.ArmKinematics(par), lim, q0, par["finger_travel"] * 1e-3, k = clip.k)
    finally:
        EP.Monitor = original
    return frames, res

def caption(image: np.ndarray, lines: List[str], bottom: List[str]) -> np.ndarray:
    from PIL import Image, ImageDraw, ImageFont
    im = Image.fromarray(image)
    d = ImageDraw.Draw(im, "RGBA")
    font = ImageFont.load_default(size = 14)
    d.rectangle([0, 0, im.width, 8 + 18 * len(lines)], fill = (0, 0, 0, 150))
    for i, t in enumerate(lines):
        d.text((8, 5 + 18 * i), t, fill = (255, 255, 255, 255), font = font)
    d.rectangle([0, im.height - 8 - 18 * len(bottom), im.width, im.height], fill = (0, 0, 0, 150))
    for i, t in enumerate(bottom):
        d.text((8, im.height - 5 - 18 * (len(bottom) - i)), t, fill = (255, 255, 255, 255), font = font)
    return np.asarray(im)

def captioned(clip: Clip, frames, res) -> List[np.ndarray]:
    outcome = "success" if res.success else f"FAILED: {res.category}"
    top = [clip.title, f"seed {clip.seed} (development set), simulation only"]
    out = []
    for t, img in frames:
        out.append(caption(img, top, [f"t = {t:4.1f} s", f"outcome: {outcome}" if t >= frames[-1][0] - 1.0 else "outcome: running"]))
    return out

def encode(images: List[np.ndarray], path: Path, fps: int = FPS):
    """Write an MP4 (H.264) or a GIF (palette, looping) with ffmpeg from raw frames."""
    h, w = images[0].shape[:2]
    if path.suffix == ".gif":
        vf = f"fps={fps},split[a][b];[a]palettegen=max_colors=96[p];[b][p]paletteuse=dither=bayer:bayer_scale=4"
        extra = ["-vf", vf, "-loop", "0"]
    else:
        extra = ["-vf", "format=yuv420p", "-c:v", "libx264", "-crf", "26", "-preset", "veryfast", "-movflags", "+faststart"]
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(fps), "-i", "-", *extra, str(path)]
    subprocess.run(cmd, input=b"".join(i.tobytes() for i in images), check = True)

def main(argv = None):
    ap = argparse.ArgumentParser(description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type = int)
    ap.add_argument("--family", choices = ("S1", "S2"), default = "S2")
    ap.add_argument("--k", type = float, default = 0.0)
    ap.add_argument("--name", default = "episode")
    ap.add_argument("--out", default = str(MEDIA))
    a = ap.parse_args(argv)
    out = Path(a.out)
    out.mkdir(parents = True, exist_ok = True)
    clips = CLIPS if a.seed is None else (Clip(a.name, a.seed, a.family, a.k, f"Randomisation k = {a.k:g}, family {a.family}"),)
    allf: List[np.ndarray] = []
    for c in clips:
        frames, res = record(c)
        imgs = captioned(c, frames, res)
        print(f"{c.name}: seed {c.seed} {c.family} k = {c.k:g}: {'success' if res.success else res.category}, {len(imgs)} frames")
        encode(imgs, out / f"{c.name}.gif")
        allf += imgs + [imgs[-1]] * FPS                          # hold the last frame for a second between clips
    encode(allf, out / ("episodes.mp4" if a.seed is None else f"{clips[0].name}.mp4"))
    return 0

if __name__ == "__main__":
    sys.exit(main())