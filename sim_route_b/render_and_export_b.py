"""Render dual-view studio MP4 + export Three.js binary trajectories for Route B (30 m Funnel Auto-Loc)."""

from __future__ import annotations

import json
import pathlib
import subprocess
import sys
import numpy as np
import mujoco

SIM_DIR = pathlib.Path(__file__).resolve().parent
ROOT_DIR = SIM_DIR.parent
OUT_DIR = ROOT_DIR / "web" / "media"
SCRATCH_DIR = pathlib.Path(r"C:\Users\11653\.gemini\antigravity\brain\4f35d74a-c8e8-49d4-b174-c3369a5bec19\scratch\route_b_frames")
sys.path.insert(0, str(SIM_DIR))

from scene_builder_b import build_spec_route_b
from controller_b import RouteBController, PHASE_NAMES

TRACKED_BODIES = [
    "uav_carrier",
    "long_sling_30m",
    "aerial_funnel_unit",
    "b02_latch_jaw_left",
    "b02_latch_jaw_right",
    "cargo_load",
    "folding_orange_target",
]

TRACKED_SITES = [
    "uav_sling_anchor",
    "funnel_clevis_site",
    "funnel_latch_center",
    "target_latch_neck",
]


def export_trajectory_bin(
    out_bin: pathlib.Path,
    cargo_mass_kg: float,
    sway_deg: float,
    wind_n: float,
    bias_xy: tuple[float, float],
    tilt_deg: float = 0.0,
    duration_s: float = 34.0,
    fps: int = 20,
) -> dict:
    spec = build_spec_route_b(cargo_mass_kg=cargo_mass_kg, target_tilt_deg=tilt_deg)
    model = spec.compile()
    data = mujoco.MjData(model)
    ctrl = RouteBController(model, data)
    ctrl.reset_mission(
        initial_sway_deg=sway_deg,
        wind_force_n=wind_n,
        gps_bias_xy=bias_xy,
        enable_antiswing=True,
        descent_speed_mps=0.95,
    )

    body_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n) for n in TRACKED_BODIES]
    site_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, n) for n in TRACKED_SITES]

    dt = model.opt.timestep
    steps_per_frame = max(1, int(round(1.0 / (fps * dt))))
    n_frames = int(duration_s * fps) + 1
    # +3: [time_s, phase_idx, latched_flag]
    floats_per_frame = len(body_ids) * 7 + len(site_ids) * 3 + 3
    buf = np.zeros((n_frames, floats_per_frame), dtype=np.float32)

    phase_times: dict[int, float] = {0: 0.0}

    def record(f_idx: int) -> None:
        col = 0
        for bid in body_ids:
            buf[f_idx, col : col + 3] = data.xpos[bid]
            buf[f_idx, col + 3 : col + 7] = data.xquat[bid]
            col += 7
        for sid in site_ids:
            buf[f_idx, col : col + 3] = data.site_xpos[sid]
            col += 3
        buf[f_idx, col] = float(data.time)
        buf[f_idx, col + 1] = float(ctrl.phase_idx)
        buf[f_idx, col + 2] = 1.0 if ctrl.latched else 0.0
        if ctrl.phase_idx not in phase_times:
            phase_times[ctrl.phase_idx] = round(float(data.time), 2)

    record(0)
    for f in range(1, n_frames):
        for _ in range(steps_per_frame):
            ctrl.step_control()
            mujoco.mj_step(model, data)
        record(f)

    out_bin.parent.mkdir(parents=True, exist_ok=True)
    buf.tofile(out_bin)
    kb = out_bin.stat().st_size / 1024.0
    print(f"Exported {out_bin.name}: {n_frames} frames x {floats_per_frame} f32 ({kb:.1f} KB) | phases={phase_times}")
    return {
        "file": f"web/media/{out_bin.name}",
        "frames": n_frames,
        "fps": fps,
        "duration_s": duration_s,
        "floats_per_frame": floats_per_frame,
        "phase_times": phase_times,
        "metrics": ctrl.metrics,
    }


def render_dual_view_mp4(out_mp4: pathlib.Path, duration_s: float = 34.0, fps: int = 24) -> None:
    spec = build_spec_route_b(cargo_mass_kg=200.0, target_tilt_deg=0.0)
    model = spec.compile()
    data = mujoco.MjData(model)
    ctrl = RouteBController(model, data)
    ctrl.reset_mission(
        initial_sway_deg=3.5,
        wind_force_n=1.6,
        gps_bias_xy=(0.14, -0.10),
        enable_antiswing=True,
        descent_speed_mps=0.95,
    )

    bid_funnel = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "aerial_funnel_unit")
    bid_cargo = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "cargo_load")

    w, h = 640, 540
    renderer = mujoco.Renderer(model, height=h, width=w)
    cam_left = mujoco.MjvCamera()
    cam_right = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam_left)
    mujoco.mjv_defaultCamera(cam_right)

    # Left: Wide mountain mission tracking view (shows 30 m rope tilt, pickup -> +12 m drop-off)
    cam_left.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam_left.azimuth = 90.0
    cam_left.elevation = -14.0
    cam_left.distance = 13.5

    # Right: Crisp close-up tracking view on funnel cone & orange folding target
    cam_right.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam_right.azimuth = 112.0
    cam_right.elevation = -16.0
    cam_right.distance = 2.35

    dt = model.opt.timestep
    steps_per_frame = max(1, int(round(1.0 / (fps * dt))))
    n_frames = int(duration_s * fps)

    SCRATCH_DIR.mkdir(parents=True, exist_ok=True)
    out_mp4.parent.mkdir(parents=True, exist_ok=True)

    keyframe_times = {2.0: "kf_01_sway.png", 12.8: "kf_02_funnel_engage.png", 21.0: "kf_03_cruise.png", 31.0: "kf_04_release.png"}
    saved_kf = set()

    smooth_left = np.array([0.5, 0.0, 2.2])
    smooth_right = np.array([0.0, 0.0, 1.35])

    total_w = w * 2 + 4
    cmd = [
        "ffmpeg", "-y",
        "-f", "rawvideo", "-vcodec", "rawvideo",
        "-s", f"{total_w}x{h}",
        "-pix_fmt", "rgb24", "-r", str(fps),
        "-i", "-",
        "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23",
        str(out_mp4),
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    assert proc.stdin is not None
    try:
        for f in range(n_frames):
            for _ in range(steps_per_frame):
                ctrl.step_control()
                mujoco.mj_step(model, data)

            pf = data.xpos[bid_funnel]
            pc = data.xpos[bid_cargo]

            tgt_left = np.array([0.6 * pc[0] + 0.4 * pf[0], 0.0, max(2.0, 0.5 * (pc[2] + pf[2]) + 1.2)])
            smooth_left = 0.90 * smooth_left + 0.10 * tgt_left
            cam_left.lookat[:] = smooth_left
            cam_left.distance = 14.5 if ctrl.phase_idx == 5 else 9.5

            tgt_right = 0.55 * pf + 0.45 * np.array([pc[0], pc[1], pc[2] + 0.85])
            smooth_right = 0.86 * smooth_right + 0.14 * tgt_right
            cam_right.lookat[:] = smooth_right
            cam_right.distance = 2.15 if ctrl.phase_idx in (1, 2, 3) else 2.85

            renderer.update_scene(data, camera=cam_left)
            img_l = renderer.render()
            renderer.update_scene(data, camera=cam_right)
            img_r = renderer.render()

            div = np.full((h, 4, 3), 24, dtype=np.uint8)
            frame = np.concatenate([img_l, div, img_r], axis=1)
            proc.stdin.write(frame.tobytes())
    finally:
        proc.stdin.close()
        proc.wait()
        renderer.close()

    for kt, kname in keyframe_times.items():
        subprocess.run(
            ["ffmpeg", "-y", "-ss", str(kt), "-i", str(out_mp4), "-frames:v", "1", str(SCRATCH_DIR / kname)],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        )

    mb = out_mp4.stat().st_size / (1024.0 * 1024.0)
    print(f"Rendered {out_mp4.name}: {n_frames} frames @ {fps}fps ({mb:.2f} MB)")


def main() -> None:
    meta_200 = export_trajectory_bin(OUT_DIR / "sim_traj_b_200kg.bin", 200.0, 3.5, 1.6, (0.14, -0.10), 0.0, 34.0, 20)
    meta_50 = export_trajectory_bin(OUT_DIR / "sim_traj_b_50kg.bin", 50.0, 2.8, 1.2, (-0.12, 0.10), 10.0, 34.0, 20)

    manifest = {
        "bodies": TRACKED_BODIES,
        "sites": TRACKED_SITES,
        "fps": 20,
        "duration_s": 34.0,
        "frames": meta_200["frames"],
        "floats_per_frame": meta_200["floats_per_frame"],
        "phase_names": PHASE_NAMES,
        "scenarios": {
            "b200": {
                "label": "200 kg（FC200 / 30 m 绳 / 5 m/s 横风）",
                "file": meta_200["file"],
                "phase_times": meta_200["phase_times"],
            },
            "b50": {
                "label": "50 kg（靶标倾斜 10° 山地不平）",
                "file": meta_50["file"],
                "phase_times": meta_50["phase_times"],
            },
        },
    }
    (OUT_DIR / "sim_manifest_b.json").write_text(json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8")
    print("Wrote web/media/sim_manifest_b.json")

    render_dual_view_mp4(OUT_DIR / "route_b_30m_sim.mp4", duration_s=34.0, fps=24)


if __name__ == "__main__":
    main()
