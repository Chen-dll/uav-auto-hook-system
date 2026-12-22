"""Export exact MuJoCo 4.2 physics trajectories to compact Float32 binary for interactive Three.js 3D web replay."""

from __future__ import annotations

import json
import pathlib
import sys
import numpy as np
import mujoco

SIM_DIR = pathlib.Path(__file__).resolve().parent
ROOT_DIR = SIM_DIR.parent
OUT_DIR = ROOT_DIR / "web" / "media"
sys.path.insert(0, str(SIM_DIR))

from scene_builder import build_spec
from sim_plugin import AutoHookController

TRACKED_BODIES = [
    "cargo_assembly",
    "drone_hover_body",
    "aerial_limit_disc",
    "hook_swivel_frame",
    "hook_jaw_left",
    "hook_jaw_right",
    "ugv_right",
    "lrod_right",
    "ugv_left",
    "lrod_left",
    "franka_link1",
    "franka_link2",
    "franka_link3",
    "franka_wrist_pitch",
    "franka_wrist",
    "finray_front",
    "finray_back",
]

TRACKED_SITES = [
    "drone_anchor_site",
    "disc_center_site",
    "swivel_bot_site",
    "hook_top_site",
    "hook_bore_site",
]


def export_scenario(out_bin: pathlib.Path, cargo_mass_kg: float, sway_mm: float, wind_n: float, hover_y_mm: float, hover_z_mm: float) -> dict:
    spec = build_spec(cargo_mass_kg=cargo_mass_kg)
    model = spec.compile()
    data = mujoco.MjData(model)
    ctrl = AutoHookController(model, data)
    ctrl.auto_cycle = False
    ctrl.reset_cycle(
        initial_sway_mm=sway_mm,
        wind_force_n=wind_n,
        hover_z_err_mm=hover_z_mm,
        hover_y_err_mm=hover_y_mm,
    )

    body_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n) for n in TRACKED_BODIES]
    site_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, n) for n in TRACKED_SITES]

    fps = 20
    duration_s = 32.0
    dt = model.opt.timestep
    steps_per_frame = max(1, int(round(1.0 / (fps * dt))))
    n_frames = int(duration_s * fps) + 1
    floats_per_frame = len(body_ids) * 7 + len(site_ids) * 3 + 2  # +2: [time_s, phase_idx]

    buf = np.zeros((n_frames, floats_per_frame), dtype=np.float32)

    def record(f_idx: int) -> None:
        col = 0
        for bid in body_ids:
            buf[f_idx, col : col + 3] = data.xpos[bid]
            buf[f_idx, col + 3 : col + 7] = data.xquat[bid]  # (w, x, y, z)
            col += 7
        for sid in site_ids:
            buf[f_idx, col : col + 3] = data.site_xpos[sid]
            col += 3
        buf[f_idx, col] = float(data.time)
        buf[f_idx, col + 1] = float(ctrl.phase_idx)

    record(0)
    for f in range(1, n_frames):
        for _ in range(steps_per_frame):
            ctrl.step_control()
            mujoco.mj_step(model, data)
        record(f)

    out_bin.parent.mkdir(parents=True, exist_ok=True)
    buf.tofile(out_bin)
    kb = out_bin.stat().st_size / 1024.0
    print(f"Exported {out_bin.name}: {n_frames} frames x {floats_per_frame} f32 ({kb:.1f} KB)")
    return {
        "file": f"web/media/{out_bin.name}",
        "frames": n_frames,
        "fps": fps,
        "duration_s": duration_s,
        "floats_per_frame": floats_per_frame,
        "bodies": TRACKED_BODIES,
        "sites": TRACKED_SITES,
    }


def main() -> None:
    meta_30 = export_scenario(OUT_DIR / "sim_traj_30kg.bin", 30.0, 160.0, 2.0, 90.0, 50.0)
    meta_200 = export_scenario(OUT_DIR / "sim_traj_200kg.bin", 200.0, 200.0, 8.0, 90.0, 50.0)
    manifest = {
        "bodies": TRACKED_BODIES,
        "sites": TRACKED_SITES,
        "fps": 20,
        "duration_s": 32.0,
        "frames": meta_30["frames"],
        "floats_per_frame": meta_30["floats_per_frame"],
        "scenarios": {
            "s30": {"label": "30 kg 偏置斜拉（Y+90, Z+50 mm）", "file": meta_30["file"]},
            "s200": {"label": "200 kg 重载参考（8 N 风扰）", "file": meta_200["file"]},
        },
    }
    (OUT_DIR / "sim_manifest.json").write_text(json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8")
    print("Wrote web/media/sim_manifest.json")


if __name__ == "__main__":
    main()
