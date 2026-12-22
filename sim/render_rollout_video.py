"""Render full-mission dual-view MP4 (Pickup -> Anti-Swing Flight -> Touchdown Auto-Unhook -> Empty Ascent)."""

from __future__ import annotations

import pathlib
import subprocess
import sys
import numpy as np
import mujoco

SIM_DIR = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(SIM_DIR))

from scene_builder import build_spec
from sim_plugin import AutoHookController


def render_video(out_mp4: pathlib.Path, cargo_mass_kg: float = 30.0, sway_mm: float = 160.0) -> None:
    spec = build_spec(cargo_mass_kg=cargo_mass_kg)
    model = spec.compile()
    data = mujoco.MjData(model)
    ctrl = AutoHookController(model, data)
    ctrl.auto_cycle = False
    ctrl.reset_cycle(initial_sway_mm=sway_mm, wind_force_n=2.0, hover_z_err_mm=50.0, hover_y_err_mm=90.0)

    w_pane, h_pane = 540, 540
    renderer = mujoco.Renderer(model, height=h_pane, width=w_pane)

    # Left camera: Wide tracking overview following drone/cargo from Pickup (X=0) to Drop-Off (X=+2.2m)
    cam_full = mujoco.MjvCamera()
    cam_full.lookat[:] = [0.0, 0.0, 0.45]
    cam_full.distance = 1.85
    cam_full.azimuth = 125.0
    cam_full.elevation = -18.0

    # Right camera: Close-Up tracking the handcuff hook (captures Grasp, Diagonal Pull, L-Rod Squeeze, AND Auto-Unhook!)
    cam_close = mujoco.MjvCamera()
    cam_close.lookat[:] = [0.0, 0.0, 0.38]
    cam_close.distance = 0.68
    cam_close.azimuth = 110.0
    cam_close.elevation = -12.0

    fps = 20
    dt = model.opt.timestep
    steps_per_frame = max(1, int(round(1.0 / (fps * dt))))
    total_frames = int(32.0 * fps)

    cmd = [
        "ffmpeg", "-y",
        "-f", "rawvideo", "-vcodec", "rawvideo",
        "-s", f"{w_pane * 2}x{h_pane}",
        "-pix_fmt", "rgb24", "-r", str(fps),
        "-i", "-",
        "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23",
        str(out_mp4),
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    assert proc.stdin is not None

    for _ in range(total_frames):
        for _ in range(steps_per_frame):
            ctrl.step_control()
            mujoco.mj_step(model, data)

        # Smoothly track drone/hook X & Z across the entire 2.2m mission!
        hx, hy, hz = data.site_xpos[ctrl.s_hook_bore]
        cx = float(data.qpos[ctrl.q_cargo])
        track_x = 0.65 * float(hx) + 0.35 * cx
        cam_full.lookat[:] = [track_x, 0.0, max(0.38, float(hz) + 0.05)]
        cam_full.distance = 1.65 if data.time < 16.0 else 2.25
        cam_close.lookat[:] = [float(hx), float(hy), max(0.24, float(hz) + 0.02)]

        renderer.update_scene(data, camera=cam_full)
        img_l = renderer.render()
        renderer.update_scene(data, camera=cam_close)
        img_r = renderer.render()
        frame = np.concatenate([img_l, img_r], axis=1)
        proc.stdin.write(frame.tobytes())

    proc.stdin.close()
    proc.wait()
    renderer.close()
    print(f"RENDERED {out_mp4} ({out_mp4.stat().st_size / 1024:.1f} KB, {total_frames} frames @ {fps}fps)")


if __name__ == "__main__":
    render_video(SIM_DIR / "auto_hook_full_mission.mp4")
