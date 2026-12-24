"""Export updated Route B 30 m trajectories (m1, m3, b1) with Standalone Side Pyramid Extraction + render verification frames."""
from __future__ import annotations

import json
import pathlib
import sys
import numpy as np
import mujoco
import struct, zlib


def save_png(path: pathlib.Path, rgb: np.ndarray) -> None:
    h, w, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[y].tobytes() for y in range(h))
    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)) + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b"")
    path.write_bytes(png)

SIM_DIR = pathlib.Path(__file__).resolve().parent
ROOT_DIR = SIM_DIR.parent
OUT_DIR = ROOT_DIR / "web" / "media"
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


def run_and_export(
    key: str,
    label: str,
    out_bin: pathlib.Path,
    cargo_mass_kg: float,
    sway_deg: float,
    wind_n: float,
    bias_xy: tuple[float, float],
    tilt_deg: float,
    enable_thrusters: bool,
    duration_s: float = 34.0,
    fps: int = 20,
    render_checks: bool = False,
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
        enable_micro_thrusters=enable_thrusters,
    )

    body_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n) for n in TRACKED_BODIES]
    site_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, n) for n in TRACKED_SITES]

    dt = model.opt.timestep
    steps_per_frame = max(1, int(round(1.0 / (fps * dt))))
    n_frames = int(duration_s * fps) + 1
    # 7*7 + 4*3 + 5 meta [latched, phaseIdx, thrustN, proofPassed, radErrMm] = 66
    floats_per_frame = len(body_ids) * 7 + len(site_ids) * 3 + 5
    buf = np.zeros((n_frames, floats_per_frame), dtype=np.float32)

    phase_times: dict[str, float] = {"0": 0.0}
    captured_dock = False
    captured_extract = False
    renderer = mujoco.Renderer(model, height=640, width=960) if render_checks else None
    cam_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "cam_dock")

    def record(f_idx: int) -> None:
        col = 0
        for bid in body_ids:
            buf[f_idx, col : col + 3] = data.xpos[bid]
            buf[f_idx, col + 3 : col + 7] = data.xquat[bid]
            col += 7
        for sid in site_ids:
            buf[f_idx, col : col + 3] = data.site_xpos[sid]
            col += 3
        p_f = data.site_xpos[ctrl.sid_funnel]
        p_s = data.site_xpos[ctrl.sid_stem]
        rad_err_mm = float(np.linalg.norm(p_f[:2] - p_s[:2]) * 1000.0)
        buf[f_idx, col] = 1.0 if ctrl.latched else 0.0
        buf[f_idx, col + 1] = float(ctrl.phase_idx)
        buf[f_idx, col + 2] = float(ctrl.last_thrust_n)
        buf[f_idx, col + 3] = 1.0 if ctrl.proof_lift_passed else 0.0
        buf[f_idx, col + 4] = rad_err_mm
        pk = str(ctrl.phase_idx)
        if pk not in phase_times:
            phase_times[pk] = round(float(data.time), 2)

    record(0)
    for f in range(1, n_frames):
        for _ in range(steps_per_frame):
            ctrl.step_control()
            mujoco.mj_step(model, data)
        record(f)
        if renderer is not None:
            if (not captured_dock) and ctrl.phase_idx == 2 and data.site_xpos[ctrl.sid_funnel][2] < 1.05:
                renderer.update_scene(data, camera=cam_id)
                save_png(SIM_DIR / "_verify_side_dock.png", renderer.render())
                captured_dock = True
            if (not captured_extract) and ctrl.phase_idx == 4 and data.xpos[ctrl.bid_cargo][2] > 0.72:
                renderer.update_scene(data, camera=cam_id)
                save_png(SIM_DIR / "_verify_side_extract.png", renderer.render())
                captured_extract = True

    if renderer is not None:
        renderer.close()

    out_bin.parent.mkdir(parents=True, exist_ok=True)
    buf.tofile(out_bin)
    m = ctrl.metrics
    print(
        f"[{key}] latch={m['latch_time_s']:.2f}s (err={m['latch_radial_err_mm']:.1f}mm) | "
        f"proof={m['proof_lift_passed']} (+{m['proof_lift_delta_m']*1000:.0f}mm) | "
        f"maxZ={m['max_cargo_z_m']:.2f}m | drop_ok={m['release_success']} (err={m['dropoff_err_mm']:.0f}mm) | "
        f"phases={phase_times}"
    )
    return {
        "label": label,
        "file": f"web/media/{out_bin.name}",
        "phase_times": phase_times,
        "metrics": {
            "latch_time_s": round(m["latch_time_s"], 2),
            "latch_radial_err_mm": round(m["latch_radial_err_mm"], 1),
            "proof_lift_passed": bool(m["proof_lift_passed"]),
            "proof_lift_delta_mm": round(m["proof_lift_delta_m"] * 1000.0, 1),
            "max_target_tilt_all_deg": round(m["max_target_tilt_all_deg"], 2),
            "dropoff_err_mm": round(m["dropoff_err_mm"], 1),
        },
    }


def main() -> None:
    scenarios = {}
    scenarios["m1"] = run_and_export(
        "m1", "标准工况：200 kg · 旁置抽离 · 5 m/s 横风（6S 涵道）",
        OUT_DIR / "sim_traj_b_m1.bin",
        cargo_mass_kg=200.0, sway_deg=3.5, wind_n=1.6, bias_xy=(0.14, -0.10), tilt_deg=0.0,
        enable_thrusters=True, duration_s=34.0, fps=20, render_checks=True,
    )
    scenarios["m3"] = run_and_export(
        "m3", "强风斜坡：200 kg · 旁置抽离 · 11 m/s 6 级阵风 + 6° 坡",
        OUT_DIR / "sim_traj_b_m3.bin",
        cargo_mass_kg=200.0, sway_deg=4.2, wind_n=3.6, bias_xy=(0.18, -0.12), tilt_deg=6.0,
        enable_thrusters=True, duration_s=34.0, fps=20, render_checks=False,
    )
    scenarios["b1"] = run_and_export(
        "b1", "对照工况：200 kg · 旁置抽离 · 仅顶部消摆（关微桨）",
        OUT_DIR / "sim_traj_b_b1.bin",
        cargo_mass_kg=200.0, sway_deg=3.5, wind_n=1.6, bias_xy=(0.14, -0.10), tilt_deg=0.0,
        enable_thrusters=False, duration_s=34.0, fps=20, render_checks=False,
    )

    manifest = {
        "bodies": TRACKED_BODIES,
        "sites": TRACKED_SITES,
        "fps": 20,
        "duration_s": 34.0,
        "frames": 681,
        "floats_per_frame": 66,
        "phase_names": PHASE_NAMES,
        "scenarios": scenarios,
    }
    (OUT_DIR / "sim_manifest_b.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    print("Wrote web/media/sim_manifest_b.json")


if __name__ == "__main__":
    main()
